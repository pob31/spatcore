#pragma once

#include <atomic>
#include <juce_core/juce_core.h>

namespace spatcore::rt {

/** True once the system has refused realtime priority to an audio thread. */
inline std::atomic<bool>& realtimePriorityRefused()
{
    static std::atomic<bool> refused { false };
    return refused;
}

/** Starts an audio worker with realtime priority, or without it where the
    system does not allow it.

    juce::Thread::startRealtimeThread() starts nothing at all when it is
    refused, which on Linux is the case for any user without an rtprio limit.
    Every renderer was then silent, with no message.

    @returns true if the thread runs. */
inline bool startAudioThread (juce::Thread& thread, const juce::Thread::RealtimeOptions& options)
{
    if (thread.isThreadRunning() || thread.startRealtimeThread (options))
        return true;

    realtimePriorityRefused().store (true);
    return thread.startThread (juce::Thread::Priority::highest);
}

} // namespace spatcore::rt
