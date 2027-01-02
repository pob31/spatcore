#pragma once

#include <juce_core/juce_core.h>

namespace spatcore::rt {

/** Milliseconds that only go forward, for how long ago something was.

    juce::Time::currentTimeMillis() is the time of day, and a show computer whose
    clock was wrong has it set back when it finds a time server: what waits for
    "now - then" then stands still until the clock has caught up. This one starts
    at no particular moment and is not the time of day: never store it, and never
    compare it with a file's or a mouse event's time. */
inline juce::int64 steadyMs() noexcept
{
    return static_cast<juce::int64> (juce::Time::getMillisecondCounterHiRes());
}

} // namespace spatcore::rt
