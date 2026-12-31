#pragma once

namespace spatcore::dsp {

//==============================================================================
/**
    A gain that is told once per device block where to go, and goes there in a
    straight line, sample by sample.

    The levels of the routing matrix are smoothed once per callback of the audio
    device. Held for a whole block they make steps: 19 % of the signal at 512
    samples for a mute, a click on any sustained low sound. A line from each value
    to the next over the length of a device block arrives just as the following
    value comes, so the steps join up into the fade they are samples of.

    Closed means at 0 and staying there: the owner skips the route.
*/
class BlockGainRamp
{
public:
    /** @param samplesPerTarget  how many samples lie between two targets: the
                                 device's block size. */
    void prepare (int samplesPerTarget) noexcept
    {
        length = samplesPerTarget > 1 ? samplesPerTarget : 1;
        reset();
    }

    void reset() noexcept
    {
        gain = target = step = 0.0f;
        left = 0;
    }

    void setTarget (float level) noexcept
    {
        if (! (level > 0.0f))
            level = 0.0f;               // also catches NaN
        if (level == target)
            return;
        target = level;
        left = length;
        step = (target - gain) / static_cast<float> (length);
    }

    /** At the target at once: for the first block after a prepare() or a reset(),
        before which nothing was sounding. */
    void settle() noexcept
    {
        gain = target;
        left = 0;
    }

    bool isClosed() const noexcept { return target == 0.0f && left == 0; }

    /** The gain for the next sample. */
    float next() noexcept
    {
        if (left > 0)
            gain = --left == 0 ? target : gain + step;
        return gain;
    }

private:
    float gain = 0.0f, target = 0.0f, step = 0.0f;
    int left = 0;
    int length = 64;
};

} // namespace spatcore::dsp

using spatcore::dsp::BlockGainRamp;
