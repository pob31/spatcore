#pragma once

#include <juce_dsp/juce_dsp.h>
#include "ReverbAlgorithm.h"
#include "../rt/ReverbDiagnostics.h"
#include "../rt/AudioParallelFor.h"

namespace spatcore::reverb {

//==============================================================================
/**
    IR (Impulse Response Convolution) reverb algorithm.

    Each node convolves its input with a loaded impulse response using
    juce::dsp::Convolution (partitioned convolution). Maximum realism
    from captured spaces.

    The full IR file is cached in memory. Trim (offset from start) and
    length (max duration) are applied from the cached buffer, so parameter
    changes don't require re-reading from disk.
*/
class IRAlgorithm : public ReverbIRAlgorithmBase
{
public:
    //==========================================================================
    void prepare (double newSampleRate, int maxBlockSize, int numNodes) override
    {
        sr = newSampleRate;
        numActiveNodes = numNodes;
        blockSize = maxBlockSize;

        spec.sampleRate = sr;
        spec.maximumBlockSize = static_cast<juce::uint32> (maxBlockSize);
        spec.numChannels = 1;

        convolvers.clear();
        loadingQueues.clear();
        processBuffers.clear();

        for (int i = 0; i < numNodes; ++i)
        {
            loadingQueues.push_back (std::make_unique<juce::dsp::ConvolutionMessageQueue> (4));
            convolvers.push_back (std::make_unique<juce::dsp::Convolution>(
                juce::dsp::Convolution::NonUniform { 2048 }, *loadingQueues.back()));

            // A new Convolution holds a unit impulse, which passes the input
            // through, and an IR takes up to a second to arrive from the loading
            // thread. The reverb is silent meanwhile, and for good without an IR.
            // Loaded before prepare(), it is in place from the first block.
            juce::AudioBuffer<float> silence (1, 1);
            silence.clear();
            convolvers.back()->loadImpulseResponse (std::move (silence), sr,
                                                    juce::dsp::Convolution::Stereo::no,
                                                    juce::dsp::Convolution::Trim::no,
                                                    juce::dsp::Convolution::Normalise::no);
            convolvers.back()->prepare (spec);

            processBuffers.push_back (juce::AudioBuffer<float> (1, maxBlockSize));
        }

        // Reload from cached buffer if available
        if (cachedIRBuffer.getNumSamples() > 0)
            applyIRToConvolvers();
    }

    void reset() override
    {
        for (auto& conv : convolvers)
            conv->reset();
    }

    void processBlock (const juce::AudioBuffer<float>& nodeInputs,
                       juce::AudioBuffer<float>& nodeOutputs,
                       int numSamples) override
    {
#if REVERB_DIAGNOSTICS
        if (diagPtr && ! convolvers.empty())
        {
            int currentSize = convolvers[0]->getCurrentIRSize();
            diagPtr->irCurrentSize.store (currentSize, std::memory_order_relaxed);

            int expectedSize = 0;
            if (cachedIRBuffer.getNumSamples() > 0)
            {
                int trimSamples = static_cast<int> (irTrimMs * 0.001f * cachedIRSampleRate);
                int startSample = juce::jmin (trimSamples, cachedIRBuffer.getNumSamples());
                int remaining = cachedIRBuffer.getNumSamples() - startSample;
                int maxLenSamples = (irLengthSec > 0.0f)
                    ? static_cast<int> (irLengthSec * cachedIRSampleRate)
                    : remaining;
                expectedSize = juce::jmin (remaining, maxLenSamples);

                // Account for JUCE internal resampling (IR file SR → system SR)
                if (cachedIRSampleRate > 0.0 && sr != cachedIRSampleRate)
                    expectedSize = static_cast<int> (expectedSize * sr / cachedIRSampleRate);
            }
            diagPtr->irExpectedSize.store (expectedSize, std::memory_order_relaxed);
            diagPtr->irFullyLoaded.store (currentSize > 1 && currentSize == expectedSize,
                                          std::memory_order_relaxed);
        }
#endif

        auto processNode = [&] (int n)
        {
            auto& conv = *convolvers[static_cast<size_t> (n)];
            auto& buf = processBuffers[static_cast<size_t> (n)];

            buf.copyFrom (0, 0, nodeInputs, n, 0, numSamples);

            auto block = juce::dsp::AudioBlock<float> (buf).getSubBlock (0, static_cast<size_t> (numSamples));
            auto context = juce::dsp::ProcessContextReplacing<float> (block);
            conv.process (context);

            nodeOutputs.copyFrom (n, 0, buf, 0, 0, numSamples);
        };

        if (parallel)
            parallel->parallelFor (numActiveNodes, processNode);
        else
            for (int n = 0; n < numActiveNodes; ++n)
                processNode (n);
    }

    void setParallelFor (AudioParallelFor* pool) override
    {
        parallel = pool;
    }

    void setParameters (const AlgorithmParameters&) override
    {
        // IR algorithm parameters (trim, length) are handled via setIRParameters()
    }

    void updateGeometry (const std::vector<NodePosition>&) override
    {
        // IR does not use geometry
    }

    //==========================================================================
    // IR-specific parameter setters
    //==========================================================================

    /** Load an IR from a pre-read buffer. The caller reads the file
        outside any lock so that file I/O never happens under the SpinLock.
        The buffer is cached so that trim/length changes don't require re-reading. */
    void loadIRFromBuffer (const juce::File& file,
                           juce::AudioBuffer<float>&& buf,
                           double fileSampleRate) override
    {
        currentIRFile = file;
        cachedIRBuffer = std::move (buf);
        cachedIRSampleRate = fileSampleRate;
        irFileDurationSec = static_cast<float> (cachedIRBuffer.getNumSamples())
                          / static_cast<float> (cachedIRSampleRate);
        applyIRToConvolvers();
    }

    /** Set IR trim time (ms from start) and max length (seconds).
        Uses the cached buffer — no file I/O. */
    void setIRParameters (float trimMs, float lengthSec) override
    {
        bool changed = (trimMs != irTrimMs || lengthSec != irLengthSec);
        irTrimMs = trimMs;
        irLengthSec = lengthSec;

        if (changed && cachedIRBuffer.getNumSamples() > 0)
            applyIRToConvolvers();
    }

    /** Get the currently loaded IR file. */
    const juce::File& getCurrentIRFile() const override { return currentIRFile; }

    /** Get the duration of the currently loaded IR file in seconds. */
    float getIRFileDuration() const override { return irFileDurationSec; }

#if REVERB_DIAGNOSTICS
    void setDiagnostics (ReverbDiagnostics* d) { diagPtr = d; }
#endif

private:
    //==========================================================================
    // Apply trim and length to cached buffer, load into all convolvers
    //==========================================================================
    void applyIRToConvolvers()
    {
        if (cachedIRBuffer.getNumSamples() == 0)
            return;

        // Trim: skip N ms from start of IR
        int trimSamples = static_cast<int> (irTrimMs * 0.001f * cachedIRSampleRate);
        int startSample = juce::jmin (trimSamples, cachedIRBuffer.getNumSamples());
        int remaining = cachedIRBuffer.getNumSamples() - startSample;

        // Length: limit to N seconds
        int maxLenSamples = (irLengthSec > 0.0f)
            ? static_cast<int> (irLengthSec * cachedIRSampleRate)
            : remaining;
        int numToUse = juce::jmin (remaining, maxLenSamples);

        if (numToUse <= 0)
            return;

        // Side by side, as the nodes are processed: the engine's thread waits for it
        const auto load = [&] (int n)
        {
            auto& conv = convolvers[static_cast<size_t> (n)];
            juce::AudioBuffer<float> trimmed (1, numToUse);
            trimmed.copyFrom (0, 0, cachedIRBuffer, 0, startSample, numToUse);

            conv->loadImpulseResponse (std::move (trimmed), cachedIRSampleRate,
                juce::dsp::Convolution::Stereo::no,
                juce::dsp::Convolution::Trim::no,
                juce::dsp::Convolution::Normalise::yes);
        };

        if (parallel != nullptr)
            parallel->parallelFor (static_cast<int> (convolvers.size()), load);
        else
            for (int n = 0; n < static_cast<int> (convolvers.size()); ++n)
                load (n);
    }

    //==========================================================================
    double sr = 48000.0;
    int numActiveNodes = 0;
    int blockSize = 256;
    AudioParallelFor* parallel = nullptr;

    juce::dsp::ProcessSpec spec {};

    // One queue per node. A convolver writes to its queue while it processes, a
    // queue takes one writer at a time, and the nodes run on several threads.
    // Short on purpose: when it is full, the convolver keeps the newest IR only,
    // where JUCE's own queue would hold a thousand of them.
    std::vector<std::unique_ptr<juce::dsp::ConvolutionMessageQueue>> loadingQueues;
    std::vector<std::unique_ptr<juce::dsp::Convolution>> convolvers;    // after the queues they write to
    std::vector<juce::AudioBuffer<float>> processBuffers;

    juce::File currentIRFile;
    float irTrimMs = 0.0f;
    float irLengthSec = 6.0f;

#if REVERB_DIAGNOSTICS
    ReverbDiagnostics* diagPtr = nullptr;
#endif

    // Cached full IR buffer (read once, reused for trim/length changes)
    juce::AudioBuffer<float> cachedIRBuffer;
    double cachedIRSampleRate = 0.0;
    float irFileDurationSec = 0.0f;
};

} // namespace spatcore::reverb

// Extraction-compat alias — app code migrates to qualified names later.
using spatcore::reverb::IRAlgorithm;
