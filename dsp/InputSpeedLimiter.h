#pragma once

#include <juce_audio_basics/juce_audio_basics.h>
#include <cmath>
#include <array>
#include <memory>
#include "../rt/SteadyTime.h"

namespace spatcore::dsp {

/**
 * Input Speed Limiter
 *
 * Provides smooth speed-limited movement for input positions with tanh-based
 * acceleration/deceleration. Target positions are interpolated to create natural
 * movement that accelerates smoothly from rest and decelerates when approaching
 * the target.
 *
 * Path Mode: When enabled, waypoints are captured during drag operations and
 * the marker follows the drawn path instead of moving in a straight line.
 *
 * Processing is performed at 50Hz (called from MainComponent timer).
 * The speed limiter sits BEFORE flip/offset/LFO in the position chain.
 */
class InputSpeedLimiter
{
public:
    InputSpeedLimiter() = default;

    //==========================================================================
    // Waypoint structure for path mode
    //==========================================================================
    struct Waypoint
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    //==========================================================================
    // Configuration
    //==========================================================================

    /** Resize for the given number of inputs */
    void resize (int numInputs)
    {
        states.resize (static_cast<size_t> (numInputs));
    }

    /** The channels behind the inputs have changed places: input i continues what
        input cameFrom[i] was doing, or starts afresh when that is -1. */
    void rearrange (const std::vector<int>& cameFrom)
    {
        auto old = std::move (states);
        states.clear();
        states.resize (old.size());

        for (size_t i = 0; i < states.size() && i < cameFrom.size(); ++i)
            if (cameFrom[i] >= 0 && cameFrom[i] < static_cast<int> (old.size()))
                states[i] = std::move (old[static_cast<size_t> (cameFrom[i])]);
    }

    /** Get number of inputs */
    int getNumInputs() const { return static_cast<int> (states.size()); }

    //==========================================================================
    // Target and Speed Settings
    //==========================================================================

    /** Set target position for an input (typically from ValueTree) */
    void setTargetPosition (int inputIndex, float x, float y, float z)
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return;

        auto& state = states[static_cast<size_t> (inputIndex)];

        // Initialize current position on first call
        if (!state.initialized)
        {
            state.currentX = x;
            state.currentY = y;
            state.currentZ = z;
            state.initialized = true;
        }

        // A place given by anything but the drag that drew the path - a cue, a
        // recall, a typed value - is where the source is wanted now: what is left
        // of the path is not walked first. The end of a drag can come after the
        // recording stopped, so it is known by its place.
        if (! state.isRecording
            && (x != state.targetX || y != state.targetY || z != state.targetZ)
            && ! (isNear (x, state.drawnTo.x) && isNear (y, state.drawnTo.y)))
            clearWaypoints (inputIndex);

        state.targetX = x;
        state.targetY = y;
        state.targetZ = z;
    }

    /** Set speed limit parameters for an input */
    void setSpeedLimit (int inputIndex, bool active, float maxSpeed)
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return;

        auto& state = states[static_cast<size_t> (inputIndex)];
        state.active = active;
        state.maxSpeed = juce::jlimit (0.01f, 20.0f, maxSpeed);
    }

    //==========================================================================
    // Processing
    //==========================================================================

    /** Process all inputs, interpolating towards targets.
        Call this at 50Hz (deltaTime = 0.02f) */
    void process (float deltaTime)
    {
        anyMoving = false;

        for (auto& state : states)
        {
            if (!state.initialized)
            {
                // Not yet initialized, wait for first target
                continue;
            }

            if (!state.active)
            {
                // Speed limit disabled - pass through target directly. The source
                // is there: it does not walk an old path when the limit comes back.
                state.currentX = state.targetX;
                state.currentY = state.targetY;
                state.currentZ = state.targetZ;
                if (state.waypointCount > 0 && ! state.isRecording)
                {
                    juce::SpinLock::ScopedLockType lock (*state.waypointLock);
                    state.waypointHead = state.waypointTail = state.waypointCount = 0;
                }
                continue;
            }

            // Maximum distance we can travel this frame
            float maxStep = state.maxSpeed * deltaTime;

            // Path mode: along the waypoints first, at constant speed, as many of
            // them as this tick's step reaches. One waypoint a tick was half the
            // speed of the hand that drew them, with a stop at each.
            // During the recording too, so the movement starts immediately, but only
            // after the first input since path mode was switched on.
            if (state.pathModeEnabled && !state.pathModeAwaitingFirstInput)
            {
                juce::SpinLock::ScopedLockType lock (*state.waypointLock);
                bool stepUsedUp = false;
                while (state.waypointCount > 0 && ! stepUsedUp)
                {
                    anyMoving = true;
                    const auto& wp = state.waypointBuffer[state.waypointTail];
                    const float toX = wp.x - state.currentX;
                    const float toY = wp.y - state.currentY;
                    const float toZ = wp.z - state.currentZ;
                    const float away = std::sqrt (toX * toX + toY * toY + toZ * toZ);
                    if (away > maxStep)
                    {
                        state.currentX += toX / away * maxStep;
                        state.currentY += toY / away * maxStep;
                        state.currentZ += toZ / away * maxStep;
                        stepUsedUp = true;
                    }
                    else
                    {
                        state.currentX = wp.x;
                        state.currentY = wp.y;
                        state.currentZ = wp.z;
                        maxStep -= away;
                        state.waypointTail = (state.waypointTail + 1) % maxWaypoints;
                        state.waypointCount--;
                    }
                }
                if (stepUsedUp)
                    continue;
            }

            // Then to the final target, with what is left of the step
            float dx = state.targetX - state.currentX;
            float dy = state.targetY - state.currentY;
            float dz = state.targetZ - state.currentZ;
            float distance = std::sqrt (dx * dx + dy * dy + dz * dz);

            // Snap threshold - close enough to target
            constexpr float snapThreshold = 0.001f;
            if (distance < snapThreshold)
            {
                state.currentX = state.targetX;
                state.currentY = state.targetY;
                state.currentZ = state.targetZ;
                continue;
            }

            // Mark that we're still moving
            anyMoving = true;
            if (maxStep <= 0.0f)
                continue;

            // tanh smoothing for natural deceleration:
            // tanh(x) approaches 1.0 when x is large, approaches x when x is small
            // This gives: full speed when far, gradual slowdown when near
            const float step = std::min (maxStep * std::tanh (distance / maxStep), distance);

            // Apply step in direction of target
            float invDist = 1.0f / distance;
            state.currentX += dx * invDist * step;
            state.currentY += dy * invDist * step;
            state.currentZ += dz * invDist * step;
        }
    }

    //==========================================================================
    // Position Access
    //==========================================================================

    /** Get the current (interpolated) position for an input.
        If speed limiting is disabled, returns the target position. */
    void getPosition (int inputIndex, float& x, float& y, float& z) const
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
        {
            x = y = z = 0.0f;
            return;
        }

        const auto& state = states[static_cast<size_t> (inputIndex)];
        x = state.currentX;
        y = state.currentY;
        z = state.currentZ;
    }

    /** Get target position for an input (the position we're moving towards) */
    void getTargetPosition (int inputIndex, float& x, float& y, float& z) const
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
        {
            x = y = z = 0.0f;
            return;
        }

        const auto& state = states[static_cast<size_t> (inputIndex)];
        x = state.targetX;
        y = state.targetY;
        z = state.targetZ;
    }

    /** Check if any input is currently moving towards its target */
    bool isAnyInputMoving() const { return anyMoving; }

    /** Check if a specific input is moving towards its target */
    bool isInputMoving (int inputIndex) const
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return false;

        const auto& state = states[static_cast<size_t> (inputIndex)];
        if (!state.active || !state.initialized)
            return false;

        // On a drawn path, which may cross the target or end where it began
        if (state.pathModeEnabled && ! state.pathModeAwaitingFirstInput && getWaypointCount (inputIndex) > 0)
            return true;

        float dx = state.targetX - state.currentX;
        float dy = state.targetY - state.currentY;
        float dz = state.targetZ - state.currentZ;
        float distance = std::sqrt (dx * dx + dy * dy + dz * dz);

        return distance >= 0.001f;
    }

    //==========================================================================
    // Path Mode Methods
    //==========================================================================

    /** Enable or disable path mode for an input */
    void setPathModeEnabled (int inputIndex, bool enabled)
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return;

        auto& state = states[static_cast<size_t> (inputIndex)];

        if (enabled && !state.pathModeEnabled)
        {
            // Path mode just enabled - clear old waypoints and await first input
            clearWaypoints (inputIndex);
            state.pathModeAwaitingFirstInput = true;
        }
        else if (!enabled)
        {
            state.pathModeAwaitingFirstInput = false;
        }

        state.pathModeEnabled = enabled;
    }

    /** Check if path mode is enabled for an input */
    bool isPathModeEnabled (int inputIndex) const
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return false;

        return states[static_cast<size_t> (inputIndex)].pathModeEnabled;
    }

    /** Start recording waypoints (call on mouseDown/drag start) */
    void startRecording (int inputIndex)
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return;

        auto& state = states[static_cast<size_t> (inputIndex)];

        // Clear waypoint queue for fresh recording
        {
            juce::SpinLock::ScopedLockType lock (*state.waypointLock);
            state.waypointHead = 0;
            state.waypointTail = 0;
            state.waypointCount = 0;
        }

        state.isRecording = true;
        state.drawnTo = { state.targetX, state.targetY, state.targetZ };
        state.lastWaypointTime = 0;
        state.pathModeAwaitingFirstInput = false;  // First input received
    }

    /** Stop recording waypoints (call on mouseUp/drag end) */
    void stopRecording (int inputIndex)
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return;

        auto& state = states[static_cast<size_t> (inputIndex)];
        state.isRecording = false;
    }

    /** Add a waypoint during recording (rate-limited internally) */
    bool addWaypoint (int inputIndex, float x, float y, float z)
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return false;

        auto& state = states[static_cast<size_t> (inputIndex)];

        if (!state.isRecording)
            return false;

        state.drawnTo = { x, y, z };        // also the points the rate limit drops

        // Rate-limit waypoint capture
        const juce::int64 now = spatcore::rt::steadyMs();
        if (now - state.lastWaypointTime < waypointIntervalMs)
            return false;

        state.lastWaypointTime = now;

        juce::SpinLock::ScopedLockType lock (*state.waypointLock);

        // Add waypoint to circular buffer
        state.waypointBuffer[state.waypointHead] = { x, y, z };
        state.waypointHead = (state.waypointHead + 1) % maxWaypoints;

        if (state.waypointCount < maxWaypoints)
        {
            state.waypointCount++;
        }
        else
        {
            // Buffer full, advance tail (drop oldest)
            state.waypointTail = (state.waypointTail + 1) % maxWaypoints;
        }

        return true;
    }

    /** Clear all waypoints for an input */
    void clearWaypoints (int inputIndex)
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return;

        auto& state = states[static_cast<size_t> (inputIndex)];
        juce::SpinLock::ScopedLockType lock (*state.waypointLock);

        state.waypointHead = 0;
        state.waypointTail = 0;
        state.waypointCount = 0;
    }

    /** Get the number of waypoints queued for an input */
    size_t getWaypointCount (int inputIndex) const
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return 0;

        const auto& state = states[static_cast<size_t> (inputIndex)];
        juce::SpinLock::ScopedLockType lock (*state.waypointLock);
        return state.waypointCount;
    }

    /** Check if an input is currently recording waypoints */
    bool isRecording (int inputIndex) const
    {
        if (inputIndex < 0 || inputIndex >= static_cast<int> (states.size()))
            return false;

        return states[static_cast<size_t> (inputIndex)].isRecording;
    }

private:
    //==========================================================================
    static bool isNear (float a, float b) noexcept { return std::abs (a - b) < 0.0005f; }

    static constexpr size_t maxWaypoints = 100;

    struct InputState
    {
        // Target position (from ValueTree/OSC)
        float targetX = 0.0f;
        float targetY = 0.0f;
        float targetZ = 0.0f;

        // Current interpolated position
        float currentX = 0.0f;
        float currentY = 0.0f;
        float currentZ = 0.0f;

        // Speed limit parameters
        bool active = false;
        float maxSpeed = 1.0f;  // m/s

        // State tracking
        bool initialized = false;

        // Path mode waypoint queue (circular buffer)
        std::array<Waypoint, maxWaypoints> waypointBuffer;
        size_t waypointHead = 0;  // Next write position
        size_t waypointTail = 0;  // Next read position
        size_t waypointCount = 0;

        // Path mode state
        bool pathModeEnabled = false;
        bool isRecording = false;
        bool pathModeAwaitingFirstInput = false;  // True until first input after path mode enabled
        juce::int64 lastWaypointTime = 0;
        Waypoint drawnTo {};            // the last place of the drag, in the queue or not

        // Thread safety for waypoint queue
        std::unique_ptr<juce::SpinLock> waypointLock = std::make_unique<juce::SpinLock>();
    };

    std::vector<InputState> states;
    bool anyMoving = false;

    static constexpr int waypointIntervalMs = 20;  // ~50Hz capture rate
};

} // namespace spatcore::dsp

// Extraction-compat aliases — app code migrates to qualified names later.
using spatcore::dsp::InputSpeedLimiter;
