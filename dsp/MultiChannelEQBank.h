#pragma once

#include <algorithm>   // std::max in prepare()
#include <array>
#include <atomic>
#include <cstdint>
#include <vector>

#include "OutputEQBiquadFilter.h"

namespace spatcore::dsp {

//==============================================================================
/**
    Multi-channel bank of NumBands biquads in series, one independent chain per
    channel.

    This is the shared core of the "per-channel bank of N biquads" pattern that
    both WFS-DIY (per-output EQ) and XOA (per-speaker compensation) hand-rolled
    identically: a std::vector of std::array<OutputEQBiquadFilter, NumBands>
    plus a parallel std::vector<std::uint8_t> of per-channel enable flags
    (std::uint8_t avoids the std::vector<bool> proxy). Filter state is private
    per channel; coefficients are per channel too, even when the host GUI keeps
    them in sync across the array.

    Threading model (the production-proven "benign staleness" pattern):
      - prepare() allocates and must be called from a non-audio thread
        (prepareToPlay / device restart).
      - setChannelEnabled() / pushBandParameters() are called from the message
        thread, typically unconditionally from a timer tick. They are cheap
        because OutputEQBiquadFilter::setParameters short-circuits on
        no-change. No lock is taken: at worst the audio thread observes a torn
        coefficient set for one tick, producing a transient, never a fault.
      - processChannel() runs on the audio thread. It is noexcept and
        allocation-free.

    PARAMETER PUSH ORDERING — IMPORTANT
    pushBandParameters() forces shape 0 (OFF, pass-through) on every band while
    the channel is currently disabled, mirroring both apps. Callers must
    therefore push the enable flag FIRST and the bands SECOND:

        bank.setChannelEnabled (c, channelParams.enabled);       // 1st
        for (int b = 0; b < NumBands; ++b)                       // 2nd
            bank.pushBandParameters (c, b, shape, freq, gainDb, q, slope);

    Pushing in the other order would latch the previous enable state into the
    coefficients for one parameter tick.

    Every index accessor bounds-checks and silently no-ops when out of range,
    so a stale channel count from the message thread can never fault the audio
    thread.

    Band shape IDs are the OutputEQBiquadFilter mapping (0 = OFF, 1 = LowCut,
    2 = LowShelf, 3 = Peak/Notch, 4 = BandPass, 5 = HighShelf, 6 = HighCut,
    7 = AllPass) — a documented int mapping, never an app enum.

    NOTE ON SCOPE: this is deliberately templated on the band COUNT only, not
    on the filter type. Both current consumers use
    std::array<OutputEQBiquadFilter, 6>, and a compile-time band count keeps
    the per-channel array flat and allocation-free. A future pass may generalise
    it over the filter type (so the 4-band reverb processors, which use
    ReverbBiquadFilter with a different shape mapping, can share it too); that
    generalisation is intentionally out of scope here.
*/
template <int NumBands>
class MultiChannelEQBank
{
public:
    MultiChannelEQBank() = default;

    //==========================================================================
    /** Allocates per-channel state for `numChannels` channels and prepares every
        filter at `newSampleRate`. All enable flags are reset to false. Call from
        a non-audio thread — this allocates. */
    void prepare (double newSampleRate, int numChannels)
    {
        sampleRate = newSampleRate;

        const int n = std::max (0, numChannels);

        filters.resize (static_cast<size_t> (n));
        channelEnabled.assign (static_cast<size_t> (n), static_cast<std::uint8_t> (0));
        pushed.assign (static_cast<size_t> (n), {});
        waiting.assign (static_cast<size_t> (n), static_cast<std::uint8_t> (0));
        ran.assign (static_cast<size_t> (n), static_cast<std::uint8_t> (0));
        numWaiting.store (0, std::memory_order_relaxed);

        for (auto& bandArray : filters)
            for (auto& f : bandArray)
                f.prepare (sampleRate);
    }

    /** Clears the filter state of every band on every channel. Coefficients and
        enable flags are left untouched. */
    void reset()
    {
        for (auto& bandArray : filters)
            for (auto& f : bandArray)
                f.reset();
    }

    /** Number of channels allocated by the last prepare() call. */
    int getNumChannels() const noexcept
    {
        return static_cast<int> (filters.size());
    }

    //==========================================================================
    /** Enables or disables a whole channel. Must be pushed BEFORE that
        channel's bands — see the ordering contract in the class docs. No-op
        when `channel` is out of range. */
    void setChannelEnabled (int channel, bool enabled) noexcept
    {
        if (! isValidChannel (channel))
            return;

        channelEnabled[static_cast<size_t> (channel)]
            = enabled ? static_cast<std::uint8_t> (1) : static_cast<std::uint8_t> (0);
    }

    /** Returns false for an out-of-range channel. */
    bool isChannelEnabled (int channel) const noexcept
    {
        if (! isValidChannel (channel))
            return false;

        return channelEnabled[static_cast<size_t> (channel)] != 0;
    }

    /** Pushes one band's parameters. The shape is forced to 0 (OFF) whenever the
        channel is currently disabled, so callers MUST call setChannelEnabled()
        for the channel first. No-op when `channel` or `band` is out of range.

        One thread pushes, and it may be another than the one that processes:
        the filter itself is changed by processChannel, between two blocks.
        Written straight into it, its five coefficients were read half old and
        half new, which for a moment is a filter nobody designed. */
    void pushBandParameters (int channel, int band, int shape, float freqHz,
                             float gainDb, float q, float slope) noexcept
    {
        if (! isValidChannel (channel) || band < 0 || band >= NumBands)
            return;

        // Disabled channel -> every band forced to OFF (shape 0).
        const int effectiveShape = channelEnabled[static_cast<size_t> (channel)] != 0
                                       ? shape : 0;

        const Band next { true, effectiveShape, freqHz, gainDb, q, slope };
        auto& held = pushed[static_cast<size_t> (channel)][static_cast<size_t> (band)];
        if (held == next)
            return;

        while (lock.test_and_set (std::memory_order_acquire)) {}   // held for a few copies, never across a block
        held = next;
        auto& channelWaits = waiting[static_cast<size_t> (channel)];
        if (channelWaits == 0)
        {
            channelWaits = 1;
            numWaiting.fetch_add (1, std::memory_order_release);
        }
        lock.clear (std::memory_order_release);
    }

    //==========================================================================
    /** Audio thread: runs the NumBands biquads in series, in ascending band
        order, over `numSamples` samples in place. No-op when the channel is
        disabled or out of range (each biquad additionally no-ops at shape 0). */
    void processChannel (int channel, float* samples, int numSamples) noexcept
    {
        if (! isValidChannel (channel) || samples == nullptr || numSamples <= 0)
            return;

        if (channelEnabled[static_cast<size_t> (channel)] == 0)
        {
            ran[static_cast<size_t> (channel)] = 0;
            return;
        }

        // Switched on: from rest, not with what was in the filters when the
        // channel was switched off, which came out as a burst
        auto& bandArray = filters[static_cast<size_t> (channel)];
        if (ran[static_cast<size_t> (channel)] == 0)
        {
            ran[static_cast<size_t> (channel)] = 1;
            for (auto& f : bandArray)
                f.reset();
        }

        if (numWaiting.load (std::memory_order_acquire) > 0)
            takePushed (static_cast<size_t> (channel), bandArray);

        for (int b = 0; b < NumBands; ++b)
            bandArray[static_cast<size_t> (b)].processBlock (samples, numSamples);
    }

private:
    //==========================================================================
    struct Band
    {
        bool  set    = false;
        int   shape  = 0;
        float freqHz = 0.0f, gainDb = 0.0f, q = 0.0f, slope = 0.0f;

        bool operator== (const Band& o) const noexcept
        {
            return set == o.set && shape == o.shape && freqHz == o.freqHz && gainDb == o.gainDb && q == o.q && slope == o.slope;
        }
    };

    /** Never waits: with a push in progress the filters stay as they are for
        this block, and change at the next. */
    void takePushed (size_t channel, std::array<OutputEQBiquadFilter, NumBands>& bandArray) noexcept
    {
        if (lock.test_and_set (std::memory_order_acquire))
            return;

        const bool waits = waiting[channel] != 0;
        std::array<Band, NumBands> bands;
        if (waits)
        {
            bands = pushed[channel];
            waiting[channel] = 0;
            numWaiting.fetch_sub (1, std::memory_order_relaxed);
        }
        lock.clear (std::memory_order_release);

        if (waits)
            for (int b = 0; b < NumBands; ++b)
                if (const auto& band = bands[static_cast<size_t> (b)]; band.set)
                    bandArray[static_cast<size_t> (b)].setParameters (band.shape, band.freqHz, band.gainDb, band.q, band.slope);
    }

    bool isValidChannel (int channel) const noexcept
    {
        return channel >= 0 && channel < static_cast<int> (filters.size());
    }

    //==========================================================================
    double sampleRate = 48000.0;

    std::vector<std::array<OutputEQBiquadFilter, NumBands>> filters;
    std::vector<std::uint8_t> channelEnabled;  // uint8_t avoids vector<bool> proxy
    std::vector<std::uint8_t> ran;             // audio thread only: enabled in the block before

    std::vector<std::array<Band, NumBands>> pushed;   // what each band was last given
    std::vector<std::uint8_t> waiting;                // channels whose filters do not have it yet
    std::atomic<int> numWaiting { 0 };
    std::atomic_flag lock = ATOMIC_FLAG_INIT;         // over pushed and waiting
};

} // namespace spatcore::dsp

// Extraction-compat aliases — app code migrates to qualified names later.
using spatcore::dsp::MultiChannelEQBank;
