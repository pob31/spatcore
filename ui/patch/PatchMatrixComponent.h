#pragma once

#include <juce_core/juce_core.h>
#include <juce_data_structures/juce_data_structures.h>
#include <juce_graphics/juce_graphics.h>
#include <juce_gui_basics/juce_gui_basics.h>

#include "PatchMatrixConfig.h"
#include "../../io/TestSignalGenerator.h"

#include <functional>
#include <vector>

namespace spatcore
{
namespace ui
{
namespace patch
{

/**
 * PatchMatrixComponent
 *
 * Custom scrollable table for audio channel patching.
 * Displays application channels (rows) × Hardware interface channels (columns).
 * Supports three modes: Scrolling, Patching, and Testing (output only).
 *
 * Mode behaviors:
 * - Scrolling: Any mouse drag scrolls viewport, no patching
 * - Patching: Left mouse drag patches channels, right mouse/3-finger drag scrolls
 * - Testing: Click output to play test signal (output patch only)
 *
 * Enforces 1:1 mapping constraint: each application channel maps to at most one
 * hardware channel, and vice versa.
 *
 * Columns at or above the patch tree's activeHardwareChannels are drawn dimmed
 * and refuse both patching and testing: the device never opened them, so they
 * have no slot in the audio callback's buffer and a test tone sent there would
 * be silent with nothing to tell the operator why.
 *
 * Everything application-specific — colours, strings, UI scale, channel names,
 * row colours, screen-reader announcements and the parameter schema — arrives
 * through PatchMatrixConfig. See the app-side shim for a worked example.
 */
class PatchMatrixComponent : public juce::Component,
                              public juce::ScrollBar::Listener,
                              public juce::ValueTree::Listener
{
public:
    enum class Mode
    {
        Scrolling,
        Patching,
        Testing  // Output patch only
    };

    struct PatchPoint
    {
        int wfsChannel;      // Row index (0-based)
        int hardwareChannel; // Column index (0-based)

        bool operator==(const PatchPoint& other) const
        {
            return wfsChannel == other.wfsChannel &&
                   hardwareChannel == other.hardwareChannel;
        }
    };

    using TestSignalGenerator = spatcore::io::TestSignalGenerator;

    /**
     * Constructor
     * @param configToUse     trees, schema and host providers — see PatchMatrixConfig
     * @param isInputPatch    true for input patch, false for output patch
     * @param testSignalGen   Pointer to test signal generator (for output patch testing mode)
     */
    PatchMatrixComponent(PatchMatrixConfig configToUse,
                         bool isInputPatch,
                         TestSignalGenerator* testSignalGen = nullptr);

    ~PatchMatrixComponent() override;

    /**
     * Set the current mode
     */
    void setMode(Mode newMode);

    /**
     * Get the current mode
     */
    Mode getMode() const { return currentMode; }

    /**
     * Load patches from ValueTree
     */
    void loadPatchesFromValueTree();

    /**
     * Save patches to ValueTree
     */
    void savePatchesToValueTree();

    /**
     * Clear all patches (for Unpatch All button)
     */
    void clearAllPatches();

    /**
     * Check if a WFS channel is patched to any hardware channel
     */
    bool isWFSChannelPatched(int wfsChannel) const;

    /**
     * Get the hardware channel a WFS channel is patched to (-1 if not patched)
     */
    int getHardwareChannelForWFS(int wfsChannel) const;

    /** All hardware channels patched to a row, ascending. For a stereo-pair
        input row the first entry is the left channel by convention (lower
        hardware column = L). Most rows hold at most one entry. */
    std::vector<int> getHardwareChannelsForWFS(int wfsChannel) const;

    /** How many hardware columns this row may hold (>= 1). Reads the host's
        rowCapacityProvider; 1 when the provider is absent. */
    int rowCapacity(int wfsChannel) const;

    /** Display id for a row (header label, announcements). Reads the host's
        rowIdProvider; row + 1 when absent (dense channel lists). */
    int rowIdFor(int row) const;

    /**
     * Callback when processing state changes (stops test signals)
     */
    void setProcessingStateChanged(bool isProcessing);

    /**
     * Clear the active test channel highlighting (called when hold is disabled)
     */
    void clearActiveTestChannel();

    /**
     * Callback for when test signal is auto-configured (so UI can sync)
     */
    std::function<void()> onTestSignalConfigured;

    /**
     * Callback for status bar messages (e.g., "Choose a Test Signal to Enable Testing")
     */
    std::function<void(const juce::String&)> onStatusMessage;

    /** Callback when patch data changes (for auto-save to disk). */
    std::function<void()> onPatchChanged;

    /** Fired before a USER patch edit mutates anything — a cell click, a drag
     *  commit, a keyboard/controller cell toggle, Unpatch All. NOT fired by the
     *  programmatic saves that react to channel-count changes: hosts use this
     *  to distinguish "the operator authored this patch" from "the component
     *  refreshed it", and a host may attach ownership side effects (WFS-DIY
     *  latches its fresh-session channel numbering here) that a mere refresh
     *  must never trigger. May fire more than once per gesture; keep it
     *  idempotent. */
    std::function<void()> onBeforeUserPatchEdit;

    //==========================================================================
    // Remote navigation / scrolling (for Stream Deck integration)
    //==========================================================================

    /** Set the selected cell and enable keyboard navigation mode. Auto-scrolls to make visible. */
    void setSelectedCell(juce::Point<int> cell);

    /** Get the currently selected cell (x=col, y=row). Returns {-1,-1} if none. */
    juce::Point<int> getSelectedCell() const { return selectedCell; }

    /** Activate (patch/unpatch or test) at the currently selected cell. */
    void activateSelectedCell();

    /** Scroll the viewport by the given number of cells. */
    void scrollByCell(int dx, int dy);

    /** Get number of hardware channels (columns). */
    int getNumHardwareChannels() const { return numHardwareChannels; }

    /** Get number of WFS channels (rows). */
    int getNumWFSChannels() const { return numWFSChannels; }

    /** Get current horizontal scroll offset in pixels. */
    int getScrollOffsetX() const { return scrollOffsetX; }

    /** Get current vertical scroll offset in pixels. */
    int getScrollOffsetY() const { return scrollOffsetY; }

    /** Get cell width in pixels (for converting scroll offsets to cell indices). */
    int getCellWidth() const { return cellWidth; }

    /** Get cell height in pixels. */
    int getCellHeight() const { return cellHeight; }

    /** Provide per-hardware-input peak dB for the Input Patch header tint.
     *  Set once at setup. Ignored when not an input patch. */
    void setHardwareInputPeakProvider(std::function<float(int)> provider)
    {
        hardwareInputPeakProvider = std::move(provider);
    }

    /** Repaint only the top header band (column headers strip). Used by the
     *  Input Patch timer to drive signal-presence tint updates without
     *  repainting the full matrix. */
    void repaintHeaderBand()
    {
        repaint(rowHeaderWidth, titleHeight,
                juce::jmax(0, getWidth() - rowHeaderWidth), headerHeight);
    }

    // Component overrides
    void paint(juce::Graphics& g) override;
    void resized() override;

    // Mouse handling
    void mouseDown(const juce::MouseEvent& e) override;
    void mouseDrag(const juce::MouseEvent& e) override;
    void mouseUp(const juce::MouseEvent& e) override;
    void mouseMove(const juce::MouseEvent& e) override;
    void mouseExit(const juce::MouseEvent& e) override;
    void mouseWheelMove(const juce::MouseEvent& event,
                        const juce::MouseWheelDetails& wheel) override;

    // Keyboard navigation for accessibility
    bool keyPressed(const juce::KeyPress& key) override;
    bool keyStateChanged(bool isKeyDown) override;
    void focusGained(FocusChangeType cause) override;
    void focusLost(FocusChangeType cause) override;

    // ScrollBar::Listener
    void scrollBarMoved(juce::ScrollBar* bar, double newRangeStart) override;

    // ValueTree::Listener (for channel count changes)
    void valueTreePropertyChanged(juce::ValueTree& tree,
                                   const juce::Identifier& property) override;
    void valueTreeChildAdded(juce::ValueTree& parent, juce::ValueTree& child) override;
    void valueTreeChildRemoved(juce::ValueTree& parent, juce::ValueTree& child, int index) override;
    void valueTreeChildOrderChanged(juce::ValueTree& parent, int, int) override;
    void valueTreeParentChanged(juce::ValueTree&) override {}

private:
    //==========================================================================
    // Host seams. Every one falls back to something usable, so a config with
    // only the trees filled in still produces a working matrix. None of them
    // caches: theme, language and scale changes land on the next repaint.

    PatchMatrixPalette palette() const
    {
        return config.paletteProvider ? config.paletteProvider() : PatchMatrixPalette {};
    }

    juce::String tr (const char* key) const
    {
        return config.translate ? config.translate (key) : juce::String (key);
    }

    float uiScale() const
    {
        return config.uiScaleProvider ? config.uiScaleProvider() : 1.0f;
    }

    juce::String channelNameFor (int channel) const
    {
        return config.channelNameProvider ? config.channelNameProvider (channel) : juce::String();
    }

    juce::Colour contrastingText (juce::Colour background) const
    {
        if (config.contrastingTextProvider)
            return config.contrastingTextProvider (background);

        return background.getBrightness() > 0.5f ? juce::Colours::black : juce::Colours::white;
    }

    void announceNow (const juce::String& text) const
    {
        if (config.announce)
            config.announce (text);
    }

    void announceHover (const juce::String& text) const
    {
        if (config.announceDebounced)
            config.announceDebounced (text);
    }

    void cancelHoverAnnouncement() const
    {
        if (config.cancelDebouncedAnnouncement)
            config.cancelDebouncedAnnouncement();
    }

    // Visual constants — scaled by global UI scale
    int sc(int ref) const { float s = uiScale(); return juce::jmax(static_cast<int>(ref * 0.65f), static_cast<int>(ref * s)); }
    int cellWidth = 40;
    int cellHeight = 30;
    int titleHeight = 22;
    int headerHeight = 50;
    int contentTop = 72;  // titleHeight + headerHeight
    int rowHeaderWidth = 120;
    int scrollBarThickness = 16;
    void updateScaledSizes() {
        cellWidth = sc(40); cellHeight = sc(30);
        titleHeight = sc(22); headerHeight = sc(50); contentTop = titleHeight + headerHeight;
        // rowBadgeWidth() reads cellHeight, hence the ordering; and the gutter
        // is ADDED to the strip rather than carved out of it, so the label
        // keeps the same width it has with the badge off.
        rowHeaderWidth = sc(120) + rowBadgeWidth(); scrollBarThickness = sc(16);
    }

    // Left gutter in every row header carrying the capacity badge. Reserved on
    // all rows although only capacity > 1 rows draw a glyph: a gutter present
    // on some rows only would make the row-id column's left edge ragged.
    int rowBadgeWidth() const
    {
        return config.showRowCapacityBadge ? static_cast<int>(cellHeight * 0.6f) : 0;
    }

    // Data
    PatchMatrixConfig config;
    juce::ValueTree patchTree;  // Reference to InputPatch or OutputPatch
    juce::ValueTree channelsTree;  // Reference to Inputs or Outputs tree
    std::vector<PatchPoint> patches;  // Active 1:1 mappings
    Mode currentMode = Mode::Scrolling;
    bool isInputPatch;
    TestSignalGenerator* testSignalGenerator;

    // Binaural channel tracking (output patch only)
    juce::ValueTree binauralTree;    // Reference to Binaural section
    int binauralFirstChannel = -1;   // First channel of binaural pair (1-based, -1 = disabled)

    // Input-patch signal-presence tint provider (peak dB per hardware input)
    std::function<float(int)> hardwareInputPeakProvider;

    // Scrolling
    juce::ScrollBar horizontalScroll{false};
    juce::ScrollBar verticalScroll{true};
    int scrollOffsetX = 0;
    int scrollOffsetY = 0;
    int maxScrollX = 0;
    int maxScrollY = 0;

    // Mouse/touch handling
    juce::Point<int> dragStartPos;
    juce::Point<int> scrollStartOffset;
    bool isDraggingToScroll = false;
    bool touchesScrolled = false;       // two fingers scrolled: none of them patches until all are up
    int touchFingerCount = 0;
    int scrollDragSourceIndex = -1;  // Track which touch source initiated scroll

    // Patching drag state
    struct PatchDragState
    {
        juce::Point<int> startCell{-1, -1};
        juce::Point<int> currentCell{-1, -1};
        std::vector<PatchPoint> previewPatches;
        bool isActive = false;
        bool isRemoval = false;     // a finger on an existing patch: gone when it lifts
    };
    PatchDragState patchDragState;
    void removePatchAt (juce::Point<int> cell);

    // Hover state
    juce::Point<int> hoveredCell{-1, -1};

    // Keyboard navigation state
    juce::Point<int> selectedCell{-1, -1};  // Currently selected cell for keyboard navigation
    bool keyboardNavigationActive = false;   // True when using arrow keys

    // Active test channel (for highlighting)
    int activeTestHardwareChannel = -1;
    bool spacebarTestActive = false;  // True when spacebar started test without hold
    bool writingPatchData = false;    // Re-entrancy guard: our own patchData save must not trigger a reload

    // Channel dimensions
    int numWFSChannels = 0;
    int numHardwareChannels = 0;
    // Number of hardware channels the currently connected audio device
    // exposes. Columns in [activeHardwareChannels, numHardwareChannels) are
    // "overflow" — drawn dimmed, blocked from new patches/tests, but still
    // unpatchable. Value <= 0 means no gating (no device / unknown).
    int activeHardwareChannels = 0;

    bool isHardwareChannelActive (int col) const
    {
        return activeHardwareChannels <= 0 || col < activeHardwareChannels;
    }

    // Helper methods
    void updateScrollBars();
    void updateChannelCounts();
    juce::Point<int> getCellAtPosition(juce::Point<float> pos) const;
    bool isCellVisible(int row, int col) const;
    juce::Rectangle<int> getCellBounds(int row, int col) const;

    // Binaural channel helpers (output patch only)
    void updateBinauralChannels();
    bool isChannelUsedByBinaural(int hardwareChannel) const;  // 0-based
    void drawHeadphonesIcon(juce::Graphics& g, juce::Rectangle<float> bounds);

    // Drawing methods
    void drawHeader(juce::Graphics& g);
    void drawRowHeaders(juce::Graphics& g);

    /** The classical stereo mark — two overlapping outlined circles — fitted
        inside `area` at its own aspect and stroked, never filled. */
    void drawStereoPairGlyph(juce::Graphics& g, juce::Rectangle<float> area, juce::Colour colour);
    void drawCells(juce::Graphics& g);
    void drawCell(juce::Graphics& g, int row, int col, juce::Rectangle<int> bounds);

    // Patching logic
    void startPatchOperation(juce::Point<int> cell);
    void updatePatchDrag(juce::Point<int> currentCell);
    void commitPatchOperation();
    void cancelPatchOperation();

    bool isPatchActive(int wfsChannel, int hwChannel) const;
    bool isValidPatch(int wfsChannel, int hwChannel) const;

    /** Remove the row's earliest-added patches until one slot is free
        (insertion order = eviction order). No-op when below capacity. */
    void evictRowToCapacity(int wfsChannel);
    juce::Colour getCellColor(int wfsChannel) const;

    // Testing mode (output patch only)
    void handleTestClick(int hardwareChannel);

    // Keyboard navigation helpers
    void scrollToMakeVisible(juce::Point<int> cell);
    void announceSelectedCell();
    void handleCellActivation(juce::Point<int> cell);

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(PatchMatrixComponent)
};

} // namespace patch
} // namespace ui
} // namespace spatcore
