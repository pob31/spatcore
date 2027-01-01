#pragma once
#if WFS_GPU_NATIVE

/*
    GpuAsyncPipeline — deadline isolation for GPU audio processing.
    Native edition: backend-agnostic port of the design proven in the
    earlier vendor-SDK prototype (same architecture, simpler internals —
    the pump drives a synchronous backend call; no executor machinery).

        audio thread:  pushInput(block) ──► in-rings        out-rings ──► popOutput(block)
                                               │                ▲
        pump thread:                 read block┘ backend->     │ write block
                                          └────  processBlock ─┘  (sync GPU launch)

    Pipeline depth D blocks = constant added latency L = D x blockSize/sr,
    which the backend PRE-SUBTRACTS from the WFS delay matrix (clamped >= 0),
    so arrival times are unchanged for all delays >= L. A GPU stall shorter
    than the cushion is absorbed invisibly; a longer one silence-fills the
    GPU outputs (counted, never blocking the audio thread).

    Field data behind the design (measured on this machine, 2026-06-11):
    desktop-compositor transients stall GPU dispatch by 3-5 ms regardless of
    API; the native Metal launch floor is 0.13-0.17 ms, so the same cushion
    is ~7x more robust here than in the vendor-SDK prototype.
*/

#include <juce_audio_basics/juce_audio_basics.h>
#include <atomic>
#include <memory>
#include <cmath>
#include <vector>

#include "../rt/AudioThreadStart.h"
#include "../rt/LockFreeRingBuffer.h"
#include "WfsGpuBackend.h"

namespace spatcore::gpu {

/** Backend-generic async pump. BackendType only needs the shared backend
    contract subset: processBlock / isReady / getLastError / getLastLaunchMs.
    The WFS and IR-reverb backends both satisfy it. */
template <typename BackendType>
class GpuAsyncPipelineT : private juce::Thread
{
public:
    static constexpr int kMinDepthBlocks = 1;
    static constexpr int kMaxDepthBlocks = 16;

    GpuAsyncPipelineT() : juce::Thread ("Native GPU Pipeline Pump") {}
    ~GpuAsyncPipelineT() override { release(); }

    /** How many blocks deep for a cushion of about cushionMs. A device block
        larger than ours is several pushes and pops back to back: the last of
        them is asked for before the first can have come back, so there have to
        be that many ready, or they come up short at every device block. */
    static int depthFor (double cushionMs, double rate, int block, int deviceBlock)
    {
        if (rate <= 0.0 || block <= 0)
            return 4;
        return juce::jlimit (kMinDepthBlocks, kMaxDepthBlocks,
                             juce::jmax ((int) std::ceil (cushionMs * rate / (1000.0 * block)),
                                         (deviceBlock + block - 1) / block));
    }

    /** Takes (non-owning) the prepared backend and starts the pump.
        The backend must already be prepare()d for the same geometry. */
    bool prepare (BackendType* backendToUse,
                  int numInputChannels,
                  int numOutputChannels,
                  int blockSizeToUse,
                  double sampleRateToUse,
                  int depthBlocksRequested)
    {
        release();

        backend = backendToUse;
        if (backend == nullptr || ! backend->isReady())
        {
            lastError = "Backend not ready";
            return false;
        }

        numIns = juce::jmax (1, numInputChannels);
        numOuts = juce::jmax (1, numOutputChannels);
        blockSize = juce::jmax (1, blockSizeToUse);
        sampleRate = sampleRateToUse;
        depthBlocks = juce::jlimit (kMinDepthBlocks, kMaxDepthBlocks, depthBlocksRequested);

        const int ringCapacity = blockSize * (depthBlocks + 8);
        ringsIn.clear();
        ringsOut.clear();
        for (int ch = 0; ch < numIns; ++ch)
        {
            ringsIn.push_back (std::make_unique<LockFreeRingBuffer>());
            ringsIn.back()->setSize (ringCapacity);
        }
        for (int ch = 0; ch < numOuts; ++ch)
        {
            ringsOut.push_back (std::make_unique<LockFreeRingBuffer>());
            ringsOut.back()->setSize (ringCapacity);
        }

        pumpIn.setSize (numIns, blockSize);
        pumpIn.clear();
        pumpOut.setSize (numOuts, blockSize);
        pumpOut.clear();
        pumpInPtrs.resize ((size_t) numIns);
        pumpOutPtrs.resize ((size_t) numOuts);
        for (int ch = 0; ch < numIns; ++ch)
            pumpInPtrs[(size_t) ch] = pumpIn.getReadPointer (ch);
        for (int ch = 0; ch < numOuts; ++ch)
            pumpOutPtrs[(size_t) ch] = pumpOut.getWritePointer (ch);

        zeroBlock.assign ((size_t) blockSize, 0.0f);
        discardScratch.assign ((size_t) blockSize * 4, 0.0f);
        fadeScratch.assign ((size_t) kSkipFadeSamples, 0.0f);
        lateSamples = 0;
        lastPopWasSilent = false;

        // Prime the cushion: D blocks of silence ahead of the consumer.
        for (int d = 0; d < depthBlocks; ++d)
            for (auto& ring : ringsOut)
                ring->write (zeroBlock.data(), blockSize);

        underrunCount.store (0, std::memory_order_relaxed);
        peakPumpMs.store (0.0f, std::memory_order_relaxed);
        lastPumpMs.store (0.0f, std::memory_order_relaxed);
        pumpFailed.store (false, std::memory_order_relaxed);
        lastError.clear();

        spatcore::rt::startAudioThread (*this, juce::Thread::RealtimeOptions {}
                                 .withApproximateAudioProcessingTime (blockSize, sampleRate));

        readyFlag.store (true, std::memory_order_release);
        return true;
    }

    /** Starts again from silence, with the backend and the depth it has: what is
        on its way through the rings goes, and `clearBackend` is called while the
        pump is stopped to clear what the backend holds. Owner's thread, with the
        audio callback held out. False when there was nothing running. */
    template <typename ClearBackend>
    bool restart (ClearBackend&& clearBackend)
    {
        if (! readyFlag.load (std::memory_order_acquire) || backend == nullptr)
            return false;

        readyFlag.store (false, std::memory_order_release);
        signalThreadShouldExit();
        notify();
        stopThread (4000);

        clearBackend();
        for (auto& ring : ringsIn)
            ring->reset();
        for (auto& ring : ringsOut)
        {
            ring->reset();
            for (int d = 0; d < depthBlocks; ++d)
                ring->write (zeroBlock.data(), blockSize);
        }
        lateSamples = 0;
        lastPopWasSilent = false;

        spatcore::rt::startAudioThread (*this, juce::Thread::RealtimeOptions {}
                                 .withApproximateAudioProcessingTime (blockSize, sampleRate));
        readyFlag.store (true, std::memory_order_release);
        return true;
    }

    void release()
    {
        readyFlag.store (false, std::memory_order_release);
        if (isThreadRunning())
        {
            signalThreadShouldExit();
            notify();
            stopThread (4000);
        }
        ringsIn.clear();
        ringsOut.clear();
        backend = nullptr;
        pumpFailed.store (false, std::memory_order_relaxed);
    }

    /** Audio thread: queue one block of input (silence for missing channels).
        Never blocks. */
    void pushInput (const juce::AudioBuffer<float>& source, int numAvailable, int startSample, int numSamples)
    {
        if (! readyFlag.load (std::memory_order_acquire))
            return;

        // All channels or none. The pump empties the last ring last, so room there
        // is room everywhere. A block left out never comes back as output: that
        // much less is late.
        if (ringsIn.back()->getAvailableSpace() < numSamples)
        {
            lateSamples = juce::jmax (0, lateSamples - numSamples);
            notify();
            return;
        }

        for (int ch = 0; ch < numIns; ++ch)
        {
            if (ch < numAvailable && ch < source.getNumChannels())
                ringsIn[(size_t) ch]->write (source.getReadPointer (ch, startSample), numSamples);
            else
                writeSilence (*ringsIn[(size_t) ch], numSamples);
        }
        notify();
    }

    /** Audio thread: pop one processed block (silence-fill + count on
        underrun). Never blocks.

        What an underrun replaced with silence still arrives, late. It is thrown
        away as soon as there is more than this block needs, or every later
        block would play that much too late. */
    bool popOutput (juce::AudioBuffer<float>& destination, int numAvailable, int startSample, int numSamples)
    {
        const int writable = juce::jmin (numAvailable, numOuts, destination.getNumChannels());

        if (! readyFlag.load (std::memory_order_acquire)
            || ringsOut.empty()
            || ringsOut.back()->getAvailableData() < numSamples)   // the pump writes the last ring last
        {
            for (int ch = 0; ch < writable; ++ch)
                destination.clear (ch, startSample, numSamples);
            if (readyFlag.load (std::memory_order_acquire))
            {
                underrunCount.fetch_add (1, std::memory_order_relaxed);
                lateSamples += numSamples;
                lastPopWasSilent = true;
            }
            return false;
        }

        const int skip = juce::jmin (lateSamples, ringsOut.back()->getAvailableData() - numSamples);
        lateSamples -= skip;
        // Out of the skipped audio into the audio on time, or out of silence.
        const int fade = (skip > 0 || lastPopWasSilent) ? juce::jmin (kSkipFadeSamples, numSamples) : 0;

        for (int ch = 0; ch < numOuts; ++ch)
        {
            auto& ring = *ringsOut[(size_t) ch];

            if (ch >= writable)
            {
                discard (ring, skip + numSamples);
                continue;
            }

            const int kept = lastPopWasSilent ? 0 : juce::jmin (fade, skip);
            if (kept > 0)
                ring.read (fadeScratch.data(), kept);
            discard (ring, skip - kept);

            float* dest = destination.getWritePointer (ch, startSample);
            ring.read (dest, numSamples);

            for (int i = 0; i < fade; ++i)
            {
                const float in = (float) (i + 1) / (float) (fade + 1);
                dest[i] = dest[i] * in + (i < kept ? fadeScratch[(size_t) i] * (1.0f - in) : 0.0f);
            }
        }

        lastPopWasSilent = false;
        return true;
    }

    bool isReady() const noexcept              { return readyFlag.load (std::memory_order_acquire); }
    /** The backend refused a block and the pump has ended: silence from here on,
        until the owner replaces it. getLastError() then says why. */
    bool hasPumpFailed() const noexcept        { return pumpFailed.load (std::memory_order_acquire); }
    juce::String getLastError() const          { return lastError; }
    int getDepthBlocks() const noexcept        { return depthBlocks; }
    double getLatencyMs() const noexcept       { return sampleRate > 0.0 ? depthBlocks * 1000.0 * blockSize / sampleRate : 0.0; }
    uint32_t getUnderrunCount() const noexcept { return underrunCount.load (std::memory_order_relaxed); }
    float getLastPumpMs() const noexcept       { return lastPumpMs.load (std::memory_order_relaxed); }
    float getAndResetPeakPumpMs() noexcept     { return peakPumpMs.exchange (0.0f, std::memory_order_relaxed); }

private:
    void run() override
    {
        const juce::ScopedNoDenormals noDenormals;     // the host side runs filters

        while (! threadShouldExit())
        {
            // The last ring of each side: the other end goes through the channels
            // in order, so what is true there is true of all of them. Testing the
            // first one could start in the middle of a write, and leave the
            // channels after it a block behind for good.
            if (ringsIn.empty()
                || ringsIn.back()->getAvailableData() < blockSize
                || ringsOut.back()->getAvailableSpace() < blockSize)
            {
                wait (50);
                continue;
            }

            for (int ch = 0; ch < numIns; ++ch)
                ringsIn[(size_t) ch]->read (pumpIn.getWritePointer (ch), blockSize);

            const bool ok = backend != nullptr
                            && backend->processBlock (pumpInPtrs.data(), pumpOutPtrs.data());

            if (! ok)
            {
                DBG ("Native GPU pipeline: backend launch failed - pump idling. "
                     + juce::String (backend != nullptr ? backend->getLastError() : "no backend"));
                lastError = backend != nullptr ? juce::String (backend->getLastError()) : juce::String ("no backend");
                if (lastError.isEmpty())
                    lastError = "the GPU stopped processing";
                pumpFailed.store (true, std::memory_order_release);   // publishes lastError
                readyFlag.store (false, std::memory_order_release);
                return;
            }

            const float ms = (float) backend->getLastLaunchMs();
            lastPumpMs.store (ms, std::memory_order_relaxed);
            if (ms > peakPumpMs.load (std::memory_order_relaxed))
                peakPumpMs.store (ms, std::memory_order_relaxed);

            for (int ch = 0; ch < numOuts; ++ch)
                ringsOut[(size_t) ch]->write (pumpOut.getReadPointer (ch), blockSize);
        }
    }

    void discard (LockFreeRingBuffer& ring, int numSamples)
    {
        while (numSamples > 0)
        {
            const int chunk = juce::jmin (numSamples, (int) discardScratch.size());
            ring.read (discardScratch.data(), chunk);
            numSamples -= chunk;
        }
    }

    void writeSilence (LockFreeRingBuffer& ring, int numSamples)
    {
        int remaining = numSamples;
        while (remaining > 0)
        {
            const int chunk = juce::jmin (remaining, (int) zeroBlock.size());
            ring.write (zeroBlock.data(), chunk);
            remaining -= chunk;
        }
    }

    BackendType* backend { nullptr }; // non-owning
    std::vector<std::unique_ptr<LockFreeRingBuffer>> ringsIn, ringsOut;
    juce::AudioBuffer<float> pumpIn, pumpOut;
    std::vector<const float*> pumpInPtrs;
    std::vector<float*> pumpOutPtrs;
    std::vector<float> zeroBlock, discardScratch, fadeScratch;

    // Audio thread only.
    static constexpr int kSkipFadeSamples = 64;
    int lateSamples { 0 };             // output still to arrive for blocks already played as silence
    bool lastPopWasSilent { false };

    int numIns { 0 }, numOuts { 0 }, blockSize { 0 }, depthBlocks { 4 };
    double sampleRate { 0.0 };
    juce::String lastError;

    std::atomic<bool> readyFlag { false };
    std::atomic<bool> pumpFailed { false };
    std::atomic<uint32_t> underrunCount { 0 };
    std::atomic<float> lastPumpMs { 0.0f };
    std::atomic<float> peakPumpMs { 0.0f };

    JUCE_DECLARE_NON_COPYABLE (GpuAsyncPipelineT)
};

/** The WFS pipeline keeps its historical name; existing callers are untouched. */
using GpuAsyncPipeline = GpuAsyncPipelineT<WfsGpuBackend>;

} // namespace spatcore::gpu

// Extraction-compat aliases — app code migrates to qualified names later.
using spatcore::gpu::GpuAsyncPipelineT;
using spatcore::gpu::GpuAsyncPipeline;

#endif // WFS_GPU_NATIVE
