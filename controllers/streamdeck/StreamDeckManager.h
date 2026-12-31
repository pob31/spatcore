#pragma once

/**
 * StreamDeckManager — High-level orchestrator for Stream Deck+ integration.
 *
 * Owns the device driver, renderer, and page registry.
 * Routes UI navigation events (tab/subtab/channel changes) to page switches.
 * Routes device events (button press, dial rotation) to the active page bindings.
 * Handles bidirectional parameter sync and ComboBox dial interaction mode.
 * Every click of a dial report counts, and a fast unpressed turn takes bigger
 * steps (StreamDeckDialAcceleration, capped by each DialBinding's
 * maxAcceleration); press + turn and combo browsing stay one step per click.
 * Announces each hardware edit gesture (onEditGestureStart) before its first
 * write, so the owner can give it one undo step - StreamDeckGestureTracker
 * says what a gesture is.
 */

#include <optional>
#include <juce_events/juce_events.h>
#include "../../control/osc/OscTransportTypes.h"
#include "StreamDeckDevice.h"
#include "StreamDeckPage.h"
#include "StreamDeckRenderer.h"
#include "StreamDeckGestureTracker.h"
#include "StreamDeckDialAcceleration.h"

namespace spatcore::controllers {

class StreamDeckManager : private juce::Timer
{
public:
    //==========================================================================
    // Construction / Destruction
    //==========================================================================

    StreamDeckManager()
    {
        // Wire device callbacks. Each input event runs inside an
        // OriginTagScope { Hardware } so any ValueTree writes the page
        // bindings perform are credited to the hardware controller in
        // change records and cross-actor notifications.
        using spatcore::control::osc::OriginTagScope;
        using spatcore::control::osc::OriginTag;
        device.onButtonPressed  = [this] (int btn) {
            OriginTagScope s { OriginTag::Hardware };
            handleButtonPressed (btn);
        };
        device.onButtonReleased = [this] (int btn) {
            OriginTagScope s { OriginTag::Hardware };
            handleButtonReleased (btn);
        };
        device.onDialRotated    = [this] (int dial, int ticks) {
            OriginTagScope s { OriginTag::Hardware };
            handleDialRotated (dial, ticks);
        };
        device.onDialPressed    = [this] (int dial) {
            OriginTagScope s { OriginTag::Hardware };
            handleDialPressed (dial);
        };
        device.onDialReleased   = [this] (int dial) {
            OriginTagScope s { OriginTag::Hardware };
            handleDialReleased (dial);
        };
        device.onConnectionChanged = [this] (bool connected) { handleConnectionChanged (connected); };

        // Don't start monitoring here — wait for setEnabled(true) after
        // the selector setting is applied, to avoid a brief flash on startup
        // when the device is set to Off or another controller.
    }

    ~StreamDeckManager() override
    {
        stopTimer();
        device.stopMonitoring();
    }

    //==========================================================================
    // Enable / Disable
    //==========================================================================

    void setEnabled (bool shouldBeEnabled)
    {
        DBG ("StreamDeckManager::setEnabled(" + juce::String (shouldBeEnabled ? "true" : "false") + ")");
        if (shouldBeEnabled)
        {
            device.startMonitoring();
            startTimer (100);
        }
        else
        {
            stopTimer();
            device.stopMonitoring();
        }
    }

    //==========================================================================
    // Page Registration
    //==========================================================================

    /** Register a page for a specific tab + subtab combination.
        @param mainTabIndex   Main tab index (0-based)
        @param subTabIndex    Subtab index within the main tab (0-based, use 0 for tabs without subtabs)
        @param page           The page definition (moved in)
    */
    void registerPage (int mainTabIndex, int subTabIndex, StreamDeckPage page)
    {
        auto key = makePageKey (mainTabIndex, subTabIndex);
        pages[key] = std::move (page);
    }

    /** Check if a page exists for a tab/subtab combination. */
    bool hasPage (int mainTabIndex, int subTabIndex) const
    {
        return pages.count (makePageKey (mainTabIndex, subTabIndex)) > 0;
    }

    //==========================================================================
    // Navigation (called by MainComponent / tab components)
    //==========================================================================

    /** Called when the main tab changes. */
    void setMainTab (int tabIndex)
    {
        if (currentMainTab == tabIndex)
            return;

        currentMainTab = tabIndex;
        exitComboMode();
        switchToCurrentPage();
    }

    /** Called when a subtab changes within the current main tab. */
    void setSubTab (int subTabIndex)
    {
        if (currentSubTab == subTabIndex)
            return;

        currentSubTab = subTabIndex;
        exitComboMode();
        switchToCurrentPage();
    }

    /** Called when the selected channel changes (e.g., input channel selection). */
    void setChannel (int channelIndex)
    {
        if (currentChannel == channelIndex)
            return;

        currentChannel = channelIndex;
        exitComboMode();
        refreshCurrentPage();
    }

    void setBrightness (int percent)
    {
        device.setBrightness (percent);
    }

    /** Get the current channel index. */
    int getChannel() const { return currentChannel; }

    /** Sync all navigation state at once (avoids redundant page switches).
        Use when switching main tabs to set correct subtab/channel before page render. */
    void syncNavigation (int mainTab, int subTab, int channel)
    {
        bool changed = (currentMainTab != mainTab)
                    || (currentSubTab != subTab)
                    || (currentChannel != channel);
        if (! changed)
            return;

        currentMainTab = mainTab;
        currentSubTab = subTab;
        currentChannel = channel;
        exitComboMode();
        switchToCurrentPage();
    }

    //==========================================================================
    // Page Rebuilding (call when bindings need to update, e.g., after channel change)
    //==========================================================================

    /** Callback the owner can set to rebuild the current page's bindings.
        Called when the channel changes or when a page refresh is needed.
        The callback receives (mainTab, subTab, channel) and should update
        the registered page's getValue/setValue callbacks. */
    std::function<void (int mainTab, int subTab, int channel)> onPageNeedsRebuild;

    /** Callback for top-row navigation buttons that switch the main tab.
        Set by the owner (MainComponent) to call tabbedComponent.setCurrentTabIndex(). */
    std::function<void (int tabIndex)> onRequestMainTabChange;

    /** Callback for top-row navigation buttons that also switch a subtab.
        Called after onRequestMainTabChange when topRowNavigateToSubTab >= 0. */
    std::function<void (int subTabIndex)> onRequestSubTabChange;

    /** Callback for top-row navigation buttons that also select an item (channel).
        Called after onRequestMainTabChange when topRowNavigateToItem >= 0.
        The itemIndex is 0-based. */
    std::function<void (int tabIndex, int itemIndex)> onRequestItemSelect;

    /** Brightness (0-100) to apply when the device (re)connects. The app
        injects its persisted setting here (extraction seam: the manager used
        to read AppSettings directly). Unset -> full brightness. */
    std::function<int()> getConnectBrightness;

    /** Called when a hardware EDIT GESTURE starts, just before its first
        write: a run of turns of one dial (a pause longer than the idle time,
        another dial or any navigation ends the run), a button press, a dial
        press that acts, a combo choice confirmed. The owner opens one undo
        step per call, so one Ctrl+Z takes back one gesture - the GUI's rule
        for a drag. `what` names the control (its parameter or label, on one
        line). Unset -> the writes land wherever the owner's undo stands. */
    std::function<void (const juce::String& what)> onEditGestureStart;

    /** The pause that ends a run of dial turns (default 800 ms). */
    void setGestureIdleMs (std::uint32_t ms) noexcept { gestures.setIdleMs (ms); }

    //==========================================================================
    // Override Page (for floating windows like Audio Interface & Patch)
    //==========================================================================

    /** Set an override page factory that takes precedence over normal tab-based pages.
        While active, the Stream Deck shows pages produced by this factory instead of
        the normal tab/subtab pages.  Used when a floating window (e.g. Patch window)
        has focus.  The factory receives the current override subtab index and should
        return a fully configured StreamDeckPage. */
    void setOverridePageFactory (std::function<StreamDeckPage (int subTab)> factory)
    {
        overridePageFactory = std::move (factory);
        overrideSubTab = 0;
        exitComboMode();
        rebuildAndRenderOverridePage();
    }

    /** Clear the override page factory, reverting to normal tab-based pages. */
    void clearOverridePageFactory()
    {
        overridePageFactory = nullptr;
        // Remove any cached override pages
        for (auto it = pages.begin(); it != pages.end(); )
        {
            if (it->first < 0)
                it = pages.erase (it);
            else
                ++it;
        }
        exitComboMode();
        switchToCurrentPage();
    }

    /** Switch the sub-tab within the override page (e.g. Input Patch → Output Patch). */
    void setOverrideSubTab (int subTab)
    {
        if (overrideSubTab == subTab || ! overridePageFactory)
            return;

        overrideSubTab = subTab;
        exitComboMode();
        rebuildAndRenderOverridePage();
    }

    /** Check whether an override page factory is currently active. */
    bool hasOverride() const { return overridePageFactory != nullptr; }

    /** Get the current override sub-tab index. */
    int getOverrideSubTab() const { return overrideSubTab; }

    //==========================================================================
    // Direct Access
    //==========================================================================

    /** Get the device for direct image sending (advanced usage). */
    StreamDeckDevice& getDevice() { return device; }

    /** Get the renderer for customization. */
    StreamDeckRenderer& getRenderer() { return renderer; }

    /** Get the current main tab index. */
    int getCurrentMainTab() const { return currentMainTab; }

    /** Get the current sub-tab index. */
    int getCurrentSubTab() const { return currentSubTab; }

    /** Set the active section on the current page (for bidirectional sync). */
    void setActiveSection (int sectionIndex)
    {
        exitComboMode();                    // the dial being browsed is another one now

        auto* page = getCurrentPage();
        if (page != nullptr && sectionIndex >= 0 && sectionIndex < page->numSections)
        {
            page->activeSectionIndex = sectionIndex;
            invalidateButtonCache();
            if (device.isConnected())
                renderer.renderAndSendFullPage (device, *page);
        }
    }

    /** Get the currently active page (nullptr if none).
        Returns the override page when an override factory is active. */
    StreamDeckPage* getCurrentPage()
    {
        if (overridePageFactory)
        {
            auto key = makePageKey (-1, overrideSubTab);
            auto it = pages.find (key);
            return (it != pages.end()) ? &it->second : nullptr;
        }

        auto key = makePageKey (currentMainTab, currentSubTab);
        auto it = pages.find (key);
        return (it != pages.end()) ? &it->second : nullptr;
    }

    /** Force a full visual refresh of the current page. */
    void refreshCurrentPage()
    {
        exitComboMode();                    // the bindings are about to be rebuilt
        invalidateButtonCache();

        if (overridePageFactory)
        {
            rebuildAndRenderOverridePage();
            return;
        }

        // Preserve the active section across page rebuilds
        int savedSection = 0;
        if (auto* page = getCurrentPage())
            savedSection = page->activeSectionIndex;

        if (onPageNeedsRebuild)
            onPageNeedsRebuild (currentMainTab, currentSubTab, currentChannel);

        if (auto* page = getCurrentPage())
        {
            page->activeSectionIndex = juce::jlimit (0, juce::jmax (0, page->numSections - 1), savedSection);

            if (device.isConnected())
                renderer.renderAndSendFullPage (device, *page);
        }
    }

private:
    //==========================================================================
    // Event Handlers
    //==========================================================================

    void handleButtonPressed (int buttonIndex)
    {
        auto* page = getCurrentPage();
        if (page == nullptr)
            return;

        if (buttonIndex < 4)
        {
            // Top row: check for custom button binding first
            if (page->topRowButtons[buttonIndex].isValid())
            {
                auto& btn = page->topRowButtons[buttonIndex];
                beginPressGesture (btn.label);
                if (btn.type == ButtonBinding::Toggle && btn.getState)
                {
                    btn.onPress();
                    if (btn.requestsPageRebuild)
                        refreshCurrentPage();
                    else
                        renderer.renderAndSendFullPage (device, *page);
                }
                else
                {
                    btn.onPress();
                }
                return;
            }

            // Then check for navigation override
            if (page->topRowNavigateToTab[buttonIndex] >= 0)
            {
                gestures.breakRun();
                if (onRequestMainTabChange)
                    onRequestMainTabChange (page->topRowNavigateToTab[buttonIndex]);
                if (page->topRowNavigateToSubTab[buttonIndex] >= 0 && onRequestSubTabChange)
                    onRequestSubTabChange (page->topRowNavigateToSubTab[buttonIndex]);
                if (page->topRowNavigateToItem[buttonIndex] >= 0 && onRequestItemSelect)
                    onRequestItemSelect (page->topRowNavigateToTab[buttonIndex], page->topRowNavigateToItem[buttonIndex]);
                return;
            }

            // Normal section selector
            if (buttonIndex < page->numSections)
            {
                exitComboMode();
                if (page->setActiveSection (buttonIndex))
                {
                    invalidateButtonCache();
                    renderer.renderAndSendFullPage (device, *page);
                }
            }
        }
        else
        {
            // Bottom row: context button (index 4-7 → binding index 0-3)
            int bindingIndex = buttonIndex - 4;
            auto& binding = page->getActiveSection().buttons[bindingIndex];

            if (! binding.isValid())
                return;

            beginPressGesture (binding.label);

            if (binding.type == ButtonBinding::Toggle && binding.getState)
            {
                binding.onPress();

                if (binding.requestsPageRebuild)
                {
                    // Rebuild page bindings (e.g., attenuation law changed dial 2)
                    refreshCurrentPage();
                }
                else
                {
                    // Re-render just this button
                    auto img = renderer.renderContextButton (binding);
                    device.setButtonImage (buttonIndex, img);
                }
            }
            else
            {
                binding.onPress();

                if (binding.requestsPageRebuild)
                    refreshCurrentPage();
            }
        }
    }

    void handleButtonReleased (int buttonIndex)
    {
        auto* page = getCurrentPage();
        if (page == nullptr || buttonIndex < 4)
            return;

        int bindingIndex = buttonIndex - 4;
        auto& binding = page->getActiveSection().buttons[bindingIndex];

        if (binding.isValid() && binding.type == ButtonBinding::Momentary && binding.onRelease)
        {
            binding.onRelease();
            auto img = renderer.renderContextButton (binding);
            device.setButtonImage (buttonIndex, img);
        }
    }

    void handleDialRotated (int dialIndex, int ticks)
    {
        auto* page = getCurrentPage();
        if (page == nullptr || dialIndex < 0 || dialIndex >= 4 || ticks == 0)
            return;

        auto& binding = page->getActiveSection().dials[dialIndex];
        if (! binding.isValid())
            return;

        if (comboModeActive && comboDialIndex == dialIndex)
        {
            // ComboBox browse mode: one option per click, never accelerated
            comboSelectedIndex += ticks;
            comboSelectedIndex = juce::jlimit (0, binding.comboOptions.size() - 1, comboSelectedIndex);

            auto img = renderer.renderLcdZoneComboMode (binding, comboSelectedIndex);
            device.setLcdZoneImage (dialIndex, img);
            return;
        }

        // ComboBox dials only respond to rotation when in combo browse mode
        if (binding.type == DialBinding::ComboBox)
            return;

        // Alt-binding mode: if dial is pressed AND an altBinding exists, use it
        const bool hasAlt = dialPressed[dialIndex] && binding.altBinding && binding.altBinding->isValid();
        const DialBinding& active = hasAlt ? *binding.altBinding : binding;

        // Use fine mode only when altBinding is NOT active (alt IS the alternate parameter)
        bool useFine = dialPressed[dialIndex] && ! hasAlt;

        // A pressed turn - fine or the alternate - is one step per click. An
        // unpressed one takes bigger steps the more clicks its report holds,
        // up to the dial's ceiling (gate on the press, not on useFine: an
        // alternate binding is pressed too).
        int steps = ticks;
        if (! dialPressed[dialIndex])
        {
            using Acceleration = StreamDeckDialAcceleration;
            steps *= Acceleration::multiplier (ticks, Acceleration::ceilingFor (active.maxAcceleration,
                                                                                active.minValue, active.maxValue,
                                                                                active.step, active.isExponential));
        }

        // One undo step per run of turns of this control: the alternate
        // binding is a control of its own.
        const std::int64_t key = (static_cast<std::int64_t> (page->activeSectionIndex) * 4 + dialIndex) * 2 + (hasAlt ? 1 : 0);
        if (gestures.turn (key, juce::Time::getMillisecondCounter()))
            beginGesture (active.paramName);

        isUpdatingFromController = true;
        float newVal = active.applyStep (steps, useFine);
        active.setValue (newVal);
        isUpdatingFromController = false;

        // Update LCD display
        auto img = renderer.renderLcdZone (active);
        device.setLcdZoneImage (dialIndex, img);
    }

    void handleDialPressed (int dialIndex)
    {
        if (dialIndex < 0 || dialIndex >= 4)
            return;

        // Track pressed state for fine-mode (press + turn = finer steps)
        dialPressed[dialIndex] = true;

        auto* page = getCurrentPage();
        if (page == nullptr)
            return;

        auto& binding = page->getActiveSection().dials[dialIndex];
        if (! binding.isValid())
            return;

        if (binding.onPress)
        {
            beginPressGesture (binding.paramName);
            binding.onPress();
            // Re-render LCD to reflect new state
            auto img = renderer.renderLcdZone (binding);
            device.setLcdZoneImage (dialIndex, img);
        }
        else if (binding.type == DialBinding::ComboBox)
        {
            if (comboModeActive && comboDialIndex == dialIndex)
            {
                // Confirm selection and exit combo mode
                beginPressGesture (binding.paramName);
                isUpdatingFromController = true;
                binding.setValue (static_cast<float> (comboSelectedIndex));
                isUpdatingFromController = false;
                exitComboMode();

                // Redraw normal LCD zone
                auto img = renderer.renderLcdZone (binding);
                device.setLcdZoneImage (dialIndex, img);
            }
            else
            {
                // Enter combo mode
                exitComboMode();
                comboModeActive = true;
                comboDialIndex = dialIndex;
                comboSelectedIndex = juce::roundToInt (binding.getValue());

                auto img = renderer.renderLcdZoneComboMode (binding, comboSelectedIndex);
                device.setLcdZoneImage (dialIndex, img);
            }
        }
        else if (binding.altBinding && binding.altBinding->isValid())
        {
            // Show alternate binding on LCD when dial is pressed
            auto img = renderer.renderLcdZone (*binding.altBinding);
            device.setLcdZoneImage (dialIndex, img);
        }
    }

    void handleDialReleased (int dialIndex)
    {
        if (dialIndex >= 0 && dialIndex < 4)
            dialPressed[dialIndex] = false;

        // Restore primary binding LCD if an alt binding was showing
        auto* page = getCurrentPage();
        if (page != nullptr && dialIndex >= 0 && dialIndex < 4)
        {
            auto& binding = page->getActiveSection().dials[dialIndex];
            if (binding.altBinding && binding.altBinding->isValid())
            {
                auto img = renderer.renderLcdZone (binding);
                device.setLcdZoneImage (dialIndex, img);
            }
        }
    }

    void handleConnectionChanged (bool connected)
    {
        DBG ("StreamDeckManager: connection " + juce::String (connected ? "established" : "lost"));

        // What was held when it went is not told to be let go
        std::fill (std::begin (dialPressed), std::end (dialPressed), false);

        if (connected)
        {
            device.setBrightness (getConnectBrightness ? getConnectBrightness() : 100);
            refreshCurrentPage();
        }
    }

    //==========================================================================
    // Timer: Periodic LCD Refresh
    //==========================================================================

    void timerCallback() override
    {
        if (! device.isConnected() || isUpdatingFromController)
            return;

        // Refresh LCD zones with current parameter values (catches external changes)
        auto* page = getCurrentPage();
        if (page == nullptr)
            return;

        const auto& section = page->getActiveSection();
        for (int i = 0; i < 4; ++i)
        {
            if (comboModeActive && comboDialIndex == i)
                continue;  // Don't overwrite combo mode display

            // Don't overwrite alt-binding LCD display while dial is pressed
            if (dialPressed[i] && section.dials[i].altBinding && section.dials[i].altBinding->isValid())
                continue;

            if (section.dials[i].isValid())
            {
                auto img = renderer.renderLcdZone (section.dials[i]);
                device.setLcdZoneImage (i, img);
            }
        }

        // Refresh bottom-row toggle buttons when their state changes from the UI
        for (int i = 0; i < 4; ++i)
        {
            const auto& btn = section.buttons[i];
            if (btn.isValid() && btn.type == ButtonBinding::Toggle && btn.getState)
            {
                bool current = btn.getState();
                if (current != cachedButtonStates[i])
                {
                    cachedButtonStates[i] = current;
                    auto img = renderer.renderContextButton (btn);
                    device.setButtonImage (4 + i, img);
                }
            }
        }

        // Refresh custom top-row toggle buttons when their state changes from the UI
        for (int i = 0; i < 4; ++i)
        {
            const auto& btn = page->topRowButtons[i];
            if (btn.isValid() && btn.type == ButtonBinding::Toggle && btn.getState)
            {
                bool current = btn.getState();
                if (current != cachedTopRowStates[i])
                {
                    cachedTopRowStates[i] = current;
                    auto img = renderer.renderContextButton (btn);
                    device.setButtonImage (i, img);
                }
            }
        }
    }

    //==========================================================================
    // Page Switching
    //==========================================================================

    void switchToCurrentPage()
    {
        invalidateButtonCache();

        if (onPageNeedsRebuild)
            onPageNeedsRebuild (currentMainTab, currentSubTab, currentChannel);

        auto* page = getCurrentPage();
        if (page != nullptr && device.isConnected())
        {
            renderer.renderAndSendFullPage (device, *page);
        }
        else if (device.isConnected())
        {
            // No page registered for this tab/subtab — clear display
            device.clearAllButtons();
            device.clearLcdStrip();
        }
    }

    //==========================================================================
    // ComboBox Mode
    //==========================================================================

    void exitComboMode()
    {
        gestures.breakRun();                // every caller is navigation or a combo choice
        comboModeActive = false;
        comboDialIndex = -1;
        comboSelectedIndex = 0;
    }

    //==========================================================================
    // Override Page Helpers
    //==========================================================================

    void rebuildAndRenderOverridePage()
    {
        if (! overridePageFactory)
            return;

        invalidateButtonCache();

        // Preserve the active section across page rebuilds
        auto key = makePageKey (-1, overrideSubTab);
        int savedSection = 0;
        {
            auto it = pages.find (key);
            if (it != pages.end())
                savedSection = it->second.activeSectionIndex;
        }

        pages[key] = overridePageFactory (overrideSubTab);

        auto* page = &pages[key];
        page->activeSectionIndex = juce::jlimit (0, juce::jmax (0, page->numSections - 1), savedSection);

        if (device.isConnected())
            renderer.renderAndSendFullPage (device, *page);
    }

    //==========================================================================
    // Helpers
    //==========================================================================

    void beginGesture (const juce::String& what)
    {
        if (onEditGestureStart)
            onEditGestureStart (what.replaceCharacters ("\r\n", "  ").trim());
    }

    /** A press is a gesture of its own, and ends any run of turns. */
    void beginPressGesture (const juce::String& what)
    {
        gestures.press();
        beginGesture (what);
    }

    static int makePageKey (int mainTab, int subTab)
    {
        return mainTab * 100 + subTab;
    }

    void invalidateButtonCache()
    {
        for (int i = 0; i < 4; ++i)
        {
            cachedButtonStates[i].reset();
            cachedTopRowStates[i].reset();
        }
    }

    //==========================================================================
    // Member Data
    //==========================================================================

    StreamDeckDevice device;
    StreamDeckRenderer renderer;
    std::map<int, StreamDeckPage> pages;

    int currentMainTab = 0;
    int currentSubTab = 0;
    int currentChannel = 0;

    // Override page factory (for floating windows)
    std::function<StreamDeckPage (int subTab)> overridePageFactory;
    int overrideSubTab = 0;

    // ComboBox interaction state
    bool comboModeActive = false;
    int comboDialIndex = -1;
    int comboSelectedIndex = 0;

    // Dial pressed state for fine-mode (press + turn = finer steps)
    bool dialPressed[4] = { false, false, false, false };

    // Cached toggle button states for detecting UI-originated changes
    // Empty = not known: drawn at the next tick. A page is drawn while a press is
    // still on its way, and "off" here would match the state it then leaves.
    std::optional<bool> cachedButtonStates[4];

    // Cached custom top-row button states for detecting UI-originated changes
    std::optional<bool> cachedTopRowStates[4];

    // Guard flag to prevent feedback loops during controller→parameter updates
    bool isUpdatingFromController = false;

    // When a run of hardware input becomes a new undo step
    StreamDeckGestureTracker gestures;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (StreamDeckManager)
};

} // namespace spatcore::controllers

// Extraction-compat alias — app code migrates to qualified names later.
using spatcore::controllers::StreamDeckManager;
