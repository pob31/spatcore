#pragma once

#include <juce_audio_basics/juce_audio_basics.h>
#include "../rt/SharedInputRingBuffer.h"
#include "../rt/AudioParallelFor.h"
#include "../dsp/AcousticSendMatrix.h"
#include "ReverbEngine.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>
#include <vector>

namespace spatcore::reverb {

/**
    Dedicated thread for computing reverb feed sums from input audio.
    Reads from shared input ring buffers, computes the input->reverb send for
    every (source, node) pair, handles downsampling, and pushes to ReverbEngine
    node inputs.

    Each send is a full acoustic path, not a bare gain: the source is read from
    a per-source delay line at the propagation delay the calculation engine
    derived from the geometry, filtered by an air-absorption high shelf, then
    scaled by the send level. That mirrors the direct WFS path
    (spatcore/wfs/InputBufferProcessor.h), which has always done all three.
    The computation itself lives in dsp/AcousticSendMatrix so it can be tested
    without a thread; this class is the plumbing around it.

    Runs one block behind the audio callback (2.67ms at 256/96kHz — imperceptible for reverb).
*/
class ReverbFeedThread : public juce::Thread
{
public:
    ReverbFeedThread() : juce::Thread("ReverbFeed") {}
    ~ReverbFeedThread() override { stopThread(2000); feedPool.shutdown(); }

    /** Optional: realtime workgroup to (re)join from the worker thread (macOS).
        Set this BEFORE prepare() — the send-path worker pool joins the same
        workgroup and is created there. */
    void setWorkgroupCoordinator (AudioWorkgroupCoordinator* c) { workgroupCoordinator = c; }

    /** Wire up the send path.

        @param reverbLevelsPtr   linear send gain,   [input * calcReverbStride + node]
        @param reverbDelaysPtr   send delay in ms,   same indexing (may be nullptr)
        @param reverbHFPtr       send HF shelf dB,   same indexing (may be nullptr)
    */
    void prepare(const std::vector<std::unique_ptr<SharedInputRingBuffer>>& sharedInputs,
                 ReverbEngine* engine,
                 const float* reverbLevelsPtr,
                 const float* reverbDelaysPtr,
                 const float* reverbHFPtr,
                 int calcReverbStride,
                 int numInputCh,
                 int numReverbNodes,
                 int blockSize,
                 int srRatio,
                 double newSampleRate)
    {
        inputBuffers.clear();
        for (auto& buf : sharedInputs)
            inputBuffers.push_back(buf.get());

        reverbEngine = engine;
        reverbLevels = reverbLevelsPtr;
        reverbDelays = reverbDelaysPtr;
        reverbHF = reverbHFPtr;
        reverbStride = calcReverbStride;
        numInputs = numInputCh;
        numRevs = numReverbNodes;
        processingBlockSize = blockSize;
        reverbSRRatio = srRatio;

        readPositions.assign(inputBuffers.size(), 0);
        consumed = 0;
        for (auto* buf : inputBuffers)
            consumed = juce::jmax(consumed, buf->getTotalWritten());

        // Temp buffer: one row per input channel for batch reading
        inputBlocks.setSize(numInputCh, blockSize);

        feedBuffer.setSize(numReverbNodes, blockSize);
        feedRowPtrs.assign((size_t)juce::jmax(0, numReverbNodes), nullptr);   // never grows in run()

        int dsBlockSize = (srRatio > 1) ? (blockSize / srRatio) : blockSize;
        downsampleBuffer.setSize(numReverbNodes, dsBlockSize);

        // Delay lines + tap cells, at DEVICE rate: the tap runs before the
        // decimation so its fractional resolution is the full one.
        sendMatrix.prepare(newSampleRate, numInputCh, numReverbNodes);

        // Node-parallel send computation. Each worker owns one node, so it
        // writes one feedBuffer row and touches only its own cell column; the
        // delay lines are written once before the sweep and read-only during it.
        // Small configurations stay sequential — the fork/join costs more than
        // the work saved.
        {
            feedPool.shutdown();
            int workers = 0;
            const size_t cells = (size_t)juce::jmax(0, numInputCh) * (size_t)juce::jmax(0, numReverbNodes);
            if (cells >= 256)
            {
                int hwThreads = static_cast<int>(std::thread::hardware_concurrency());
                workers = juce::jmin(hwThreads / 2 - 1, numReverbNodes - 1);
                workers = juce::jlimit(0, 3, workers);
            }
            double blockMs = newSampleRate > 0.0 ? (blockSize / newSampleRate) * 1000.0 : 0.0;
            feedPool.prepare(workers, blockMs, blockMs, workgroupCoordinator);
        }
    }

    void notifyInputAvailable()
    {
        dataReady.store(true, std::memory_order_release);
        notify();
    }

    /** Forget the send delay lines before the next batch: up to a second of what
        was playing when processing stopped. */
    void requestClear()
    {
        clearRequested.store(true, std::memory_order_release);
    }

    void setMuted(bool muted)
    {
        isMuted.store(muted, std::memory_order_relaxed);
    }

    void updateReverbMatrices(const float* newLevelsPtr, const float* newDelaysPtr,
                              const float* newHFPtr, int newStride, int newNumReverbs)
    {
        // Publish the tuple under a brief SpinLock so the worker thread can
        // never observe a torn (pointers, stride, count) update. Matches the
        // pattern used for pendingPreParams / pendingPostParams in
        // ReverbEngine. The worker snapshots once per batch in run(); the
        // hot inner loop never touches this lock.
        juce::SpinLock::ScopedLockType lock (matrixLock);
        reverbLevels = newLevelsPtr;
        reverbDelays = newDelaysPtr;
        reverbHF = newHFPtr;
        reverbStride = newStride;
        numRevs = newNumReverbs;
    }

    //==========================================================================
    // Duty telemetry — always-on (GPU host-path optimization M0). One
    // steady_clock pair per processed batch (~750/s at 96k/128) is noise;
    // relaxed atomics, read by the 20 Hz metering sampler on the message
    // thread. Non-destructive (no reset-on-read).
    //==========================================================================

    /** Microseconds spent computing the last feed batch (read inputs + gated
        mix + downsample + push). 0 until the first batch. */
    float getLastBatchUs() const noexcept
    {
        return lastBatchUs.load (std::memory_order_relaxed);
    }

    /** Batches processed since prepare (wraps; UI uses it as a liveness tick). */
    uint32_t getBatchCount() const noexcept
    {
        return batchCounter.load (std::memory_order_relaxed);
    }

private:
    void run() override
    {
        const juce::ScopedNoDenormals noDenormals;     // a shelf per source and node, silent most of the time

        // Audio workgroup membership: token lives on (and is destroyed on) this thread.
        juce::WorkgroupToken wgToken;
        uint32_t wgSeenGeneration = 0;

        while (!threadShouldExit())
        {
            if (workgroupCoordinator != nullptr)
                workgroupCoordinator->joinIfChanged(wgToken, wgSeenGeneration);

            if (!dataReady.load(std::memory_order_acquire))
            {
                wait(1);
                continue;
            }
            dataReady.store(false, std::memory_order_relaxed);

            // Snapshot the (levels, delays, HF, stride, numRevs) tuple once per
            // batch under the matrix lock. The rest of this batch uses only the
            // locals, so the inner per-sample / per-input / per-node loop runs
            // with zero synchronisation. A matrix update via
            // updateReverbMatrices() becomes visible on the *next* batch — one
            // block of stale values is inaudible for reverb send routing (matrix
            // updates happen at user-interaction cadence, not per block), and
            // the delay smoothers absorb any step.
            const float* levelsSnap;
            const float* delaysSnap;
            const float* hfSnap;
            int strideSnap;
            int numRevsSnap;
            {
                juce::SpinLock::ScopedLockType lock (matrixLock);
                levelsSnap  = reverbLevels;
                delaysSnap  = reverbDelays;
                hfSnap      = reverbHF;
                strideSnap  = reverbStride;
                numRevsSnap = juce::jmin (numRevs, sendMatrix.getPreparedNodes());
            }

            if (reverbEngine == nullptr || numRevsSnap <= 0 || numInputs <= 0)
                continue;

            int numSamples = processingBlockSize;

            skipWhatWasOverwritten(numSamples, numRevsSnap);

            // Check all channels have enough data
            int minAvail = std::numeric_limits<int>::max();
            for (int ch = 0; ch < numInputs && ch < (int)inputBuffers.size(); ++ch)
                minAvail = juce::jmin(minAvail, inputBuffers[ch]->getAvailableAt(readPositions[ch]));

            if (minAvail < numSamples)
                continue;

            // One flag can stand for several blocks when this thread was held
            // up. Left in the ring they would delay the reverb for good.
            if (minAvail >= 2 * numSamples)
                dataReady.store(true, std::memory_order_relaxed);

            // Duty telemetry: time the real batch work (input read + gated mix
            // + downsample + push). Early-outs above (no data / no engine) are
            // idle, not work, and stay untimed.
            const auto batchStart = std::chrono::steady_clock::now();

            // Read all input channels into temp buffers (one read per channel)
            for (int ch = 0; ch < numInputs && ch < (int)inputBuffers.size(); ++ch)
                inputBuffers[ch]->readWithPosition(readPositions[ch], inputBlocks.getWritePointer(ch), numSamples);

            if (clearRequested.exchange(false, std::memory_order_acquire))
                sendMatrix.reset();

            // Publish this batch into the per-source delay lines. Done even when
            // muted, so unmuting does not replay stale history.
            sendMatrix.writeInputs(inputBlocks, numSamples);

            int pushSamples = numSamples / reverbSRRatio;
            const bool hasRoom = reverbEngine->hasRoomForAll(pushSamples);

            if (isMuted.load(std::memory_order_relaxed))
            {
                // Push silence — reverb tail decays naturally
                for (int revIdx = 0; revIdx < numRevsSnap; ++revIdx)
                {
                    downsampleBuffer.clear(revIdx, 0, pushSamples);
                    pushOrLose(hasRoom, revIdx, downsampleBuffer.getReadPointer(revIdx), pushSamples);
                }
            }
            else
            {
                // Resolve the feed-row write pointers on THIS thread:
                // AudioBuffer::getWritePointer clears the buffer's isClear flag
                // as a side effect, so calling it from N workers at once is a
                // data race. Each worker then owns one row pointer.
                for (int r = 0; r < numRevsSnap; ++r)
                    feedRowPtrs[(size_t)r] = feedBuffer.getWritePointer(r);

                // Compute the sends. One node per work item: delay-tap, shelf
                // and level for every source feeding it.
                feedPool.parallelFor(numRevsSnap, [&](int revIdx)
                {
                    sendMatrix.computeNodeFeed(feedRowPtrs[(size_t)revIdx], numSamples, revIdx,
                                               levelsSnap, delaysSnap, hfSnap, strideSnap);
                });

                // Downsample and push (serial: pushNodeInput notifies the engine)
                for (int revIdx = 0; revIdx < numRevsSnap; ++revIdx)
                {
                    float* feedData = feedRowPtrs[(size_t)revIdx];

                    if (reverbSRRatio > 1)
                    {
                        float* dsData = downsampleBuffer.getWritePointer(revIdx);
                        float invRatio = 1.0f / static_cast<float>(reverbSRRatio);
                        for (int i = 0; i < pushSamples; ++i)
                        {
                            float sum = 0.0f;
                            for (int j = 0; j < reverbSRRatio; ++j)
                                sum += feedData[i * reverbSRRatio + j];
                            dsData[i] = sum * invRatio;
                        }
                        pushOrLose(hasRoom, revIdx, dsData, pushSamples);
                    }
                    else
                    {
                        pushOrLose(hasRoom, revIdx, feedData, numSamples);
                    }
                }
            }

            sendMatrix.advance(numSamples);
            consumed += static_cast<std::uint64_t>(numSamples);

            lastBatchUs.store(std::chrono::duration<float, std::micro>(
                                  std::chrono::steady_clock::now() - batchStart).count(),
                              std::memory_order_relaxed);
            batchCounter.fetch_add(1, std::memory_order_relaxed);
        }
    }

    /** The rings keep a few blocks. Held up for longer, this thread would read
        audio that is being overwritten, and the ring's positions cannot tell it
        so (see SharedInputRingBuffer::getTotalWritten). Go to the newest block
        instead, and feed the engine silence for what was lost: its output
        cushion counts on one block in for every block out. */
    void skipWhatWasOverwritten(int numSamples, int numNodes)
    {
        const auto* ring = inputBuffers.empty() ? nullptr : inputBuffers.back();   // the last one written
        if (ring == nullptr || ring->getBufferSize() <= 2 * numSamples)
            return;

        const std::uint64_t written = ring->getTotalWritten();
        if (written < consumed)   // the rings were reset
        {
            consumed = written;
            return;
        }

        const std::uint64_t behind = written - consumed;
        if (behind <= static_cast<std::uint64_t>(ring->getBufferSize() - numSamples))
            return;

        const int blocksLost = static_cast<int>(behind / static_cast<std::uint64_t>(numSamples)) - 1;
        if (blocksLost <= 0)
            return;

        const std::uint64_t lost = static_cast<std::uint64_t>(blocksLost) * static_cast<std::uint64_t>(numSamples);
        for (size_t ch = 0; ch < readPositions.size(); ++ch)
        {
            const auto size = static_cast<std::uint64_t>(inputBuffers[ch]->getBufferSize());
            readPositions[ch] = static_cast<int>((static_cast<std::uint64_t>(readPositions[ch]) + lost) % size);
        }
        consumed += lost;

        const int pushSamples = numSamples / reverbSRRatio;
        const int silentBlocks = juce::jmin(blocksLost, 16);   // half the engine's ring
        for (int revIdx = 0; revIdx < numNodes; ++revIdx)      // the rest will never come
            reverbEngine->noteLostInput(revIdx, (blocksLost - silentBlocks) * pushSamples);
        inputBlocks.clear();
        downsampleBuffer.clear();
        for (int b = 0; b < silentBlocks; ++b)
        {
            sendMatrix.writeInputs(inputBlocks, numSamples);
            sendMatrix.advance(numSamples);
            const bool hasRoom = reverbEngine->hasRoomForAll(pushSamples);
            for (int revIdx = 0; revIdx < numNodes; ++revIdx)
                pushOrLose(hasRoom, revIdx, downsampleBuffer.getReadPointer(revIdx), pushSamples);
        }
    }

    /** All the nodes of a block or none of them: see hasRoomForAll(). */
    void pushOrLose(bool hasRoom, int node, const float* data, int numSamples)
    {
        if (hasRoom)
            reverbEngine->pushNodeInput(node, data, numSamples);
        else
            reverbEngine->noteLostInput(node, numSamples);
    }

    std::vector<SharedInputRingBuffer*> inputBuffers;
    std::vector<int> readPositions;
    std::uint64_t consumed = 0;   // samples taken from each ring, against its getTotalWritten()
    ReverbEngine* reverbEngine = nullptr;
    AudioWorkgroupCoordinator* workgroupCoordinator = nullptr;

    // (reverbLevels, reverbDelays, reverbHF, reverbStride, numRevs) form a
    // tuple published by updateReverbMatrices() from the message thread and
    // consumed by run() on the worker thread. matrixLock serialises publication
    // so the worker never observes a torn tuple. See updateReverbMatrices() and
    // run() for the read-snapshot pattern.
    const float* reverbLevels = nullptr;
    const float* reverbDelays = nullptr;
    const float* reverbHF = nullptr;
    int reverbStride = 0;
    int numRevs = 0;
    juce::SpinLock matrixLock;

    int numInputs = 0;
    int processingBlockSize = 256;
    int reverbSRRatio = 1;
    std::atomic<bool> dataReady{false};
    std::atomic<bool> isMuted{false};
    std::atomic<bool> clearRequested{false};

    // Always-on duty telemetry (see accessors above)
    std::atomic<float> lastBatchUs{0.0f};
    std::atomic<uint32_t> batchCounter{0};

    juce::AudioBuffer<float> inputBlocks;      // numInputs channels, one block each
    juce::AudioBuffer<float> feedBuffer;       // numReverbs channels, feed sums
    std::vector<float*> feedRowPtrs;           // resolved per batch, feed thread only
    juce::AudioBuffer<float> downsampleBuffer;

    spatcore::dsp::AcousticSendMatrix sendMatrix;   // the actual send computation
    AudioParallelFor feedPool;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(ReverbFeedThread)
};

} // namespace spatcore::reverb

// Extraction-compat alias — app code migrates to qualified names later.
using spatcore::reverb::ReverbFeedThread;
