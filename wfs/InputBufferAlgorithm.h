#pragma once

#include "InputBufferProcessor.h"
#include "../rt/AudioThreadStart.h"
#include "../dsp/OutputLevelDetector.h"
#include <vector>
#include <memory>
#include <atomic>

namespace spatcore::wfs {

//==============================================================================
/**
    Input-based WFS algorithm using read-time delays.

    Strategy:
    - One processing thread per input channel
    - Each thread reads from its input, applies delays, and writes to all outputs
    - Delay calculation happens at read time (when generating output)

    This class manages a collection of InputBufferProcessor instances.
*/
class InputBufferAlgorithm
{
public:
    InputBufferAlgorithm() = default;
    ~InputBufferAlgorithm()
    {
        clear();
    }

    /** Optional audio workgroup; applied to each processor before its thread starts. */
    void setWorkgroupCoordinator (AudioWorkgroupCoordinator* c) { workgroupCoordinator = c; }

    void prepare(int numInputs,
                int numOutputs,
                double sampleRate,
                int blockSize,
                const float* delayTimesPtr,
                const float* levelsPtr,
                bool processingEnabled,
                const float* hfAttenuationPtr = nullptr,
                const float* frDelayTimesPtr = nullptr,
                const float* frLevelsPtr = nullptr,
                const float* frHFAttenuationPtr = nullptr)
    {
        // Store for output metering
        cachedNumOutputs = numOutputs;
        cachedSampleRate = sampleRate;
        cachedBlockSize = blockSize;

        // Create input-based processors (one thread per input channel)
        for (int i = 0; i < numInputs; ++i)
        {
            auto processor = std::make_unique<InputBufferProcessor>(i, numOutputs,
                                                                     delayTimesPtr,
                                                                     levelsPtr,
                                                                     hfAttenuationPtr,
                                                                     frDelayTimesPtr,
                                                                     frLevelsPtr,
                                                                     frHFAttenuationPtr);
            processor->prepare(sampleRate, blockSize);
            inputProcessors.push_back(std::move(processor));
        }

        // Create output level detectors (one per output channel)
        outputDetectors.clear();
        for (int i = 0; i < numOutputs; ++i)
        {
            auto detector = std::make_unique<OutputLevelDetector>();
            detector->prepare(sampleRate);
            outputDetectors.push_back(std::move(detector));
        }

        alignment.prepare((int)inputProcessors.size(), blockSize);
        inputPushed.assign(inputProcessors.size(), {});
        tempBuffer.setSize(1, blockSize);
        for (auto& processor : inputProcessors)
            processor->primeOutputs(WorkerAlignment::headStart(blockSize));

        // Start threads AFTER all processors are created and prepared
        for (auto& processor : inputProcessors)
        {
            processor->setProcessingEnabled(processingEnabled);
            processor->setWorkgroupCoordinator(workgroupCoordinator);
            spatcore::rt::startAudioThread (*processor, juce::Thread::RealtimeOptions{}
                                                .withApproximateAudioProcessingTime (blockSize, sampleRate));
        }
    }

    /** Processing has stopped: forget what the delay lines and rings hold, or
        the next start plays it, however long ago it was. Owner's thread, with
        the audio callback held out. The filters keep their settings, which
        prepare() would put back to their defaults. */
    void clearHistory()
    {
        for (auto& processor : inputProcessors)
            processor->stopThread(1000);

        alignment.prepare((int)inputProcessors.size(), cachedBlockSize);
        inputPushed.assign(inputProcessors.size(), {});

        for (auto& processor : inputProcessors)
        {
            processor->reset();
            processor->primeOutputs(WorkerAlignment::headStart(cachedBlockSize));
            spatcore::rt::startAudioThread (*processor, juce::Thread::RealtimeOptions{}
                                                .withApproximateAudioProcessingTime (cachedBlockSize, cachedSampleRate));
        }
    }

    void reprepare(double sampleRate, int blockSize, bool processingEnabled)
    {
        cachedSampleRate = sampleRate;
        cachedBlockSize = blockSize;

        // Stop threads first
        for (auto& processor : inputProcessors)
            processor->stopThread(1000);

        alignment.prepare((int)inputProcessors.size(), blockSize);
        inputPushed.assign(inputProcessors.size(), {});
        tempBuffer.setSize(1, blockSize);

        // Re-prepare input processors and restart
        for (auto& processor : inputProcessors)
        {
            processor->prepare(sampleRate, blockSize);
            processor->primeOutputs(WorkerAlignment::headStart(blockSize));
            processor->setProcessingEnabled(processingEnabled);
            processor->setWorkgroupCoordinator(workgroupCoordinator);
            spatcore::rt::startAudioThread (*processor, juce::Thread::RealtimeOptions{}
                                                .withApproximateAudioProcessingTime (blockSize, sampleRate));
        }

        // Re-prepare output detectors
        for (auto& detector : outputDetectors)
            detector->prepare(sampleRate);
    }

    void processBlock(const juce::AudioSourceChannelInfo& bufferToFill,
                     const juce::AudioBuffer<float>& inputBuffer,
                     int numInputChannels,
                     int numOutputChannels)
    {
        auto totalChannels = bufferToFill.buffer->getNumChannels();
        auto numSamples = bufferToFill.numSamples;

        if (inputProcessors.empty())
        {
            bufferToFill.clearActiveBufferRegion();
            return;
        }

        // Determine actual available channels
        auto numChannels = juce::jmin(numInputChannels, inputBuffer.getNumChannels(), (int)inputProcessors.size());

        // Step 1: Distribute input data to each input processor thread
        for (int inChannel = 0; inChannel < numChannels; ++inChannel)
        {
            if (inputProcessors[inChannel] != nullptr)
            {
                auto* inputData = inputBuffer.getReadPointer(inChannel, bufferToFill.startSample);
                const int taken = inputProcessors[inChannel]->pushInput(inputData, numSamples);

                auto& pushed = inputPushed[(size_t)inChannel];
                pushed.taken += (std::uint32_t)taken;
                if (taken < numSamples)
                    pushed.gap = { pushed.taken, pushed.gap.lost + (std::uint32_t)(numSamples - taken) };
            }
        }

        // Step 2: Clear output buffer
        bufferToFill.clearActiveBufferRegion();

        // Step 3: Sum outputs from all input processors to output channels
        tempBuffer.setSize(1, juce::jmax(numSamples, tempBuffer.getNumSamples()), false, false, true);
        const int numOutputs = juce::jmin(numOutputChannels, totalChannels, cachedNumOutputs);
        const auto ready = [this, numOutputs](int input) { return inputProcessors[(size_t)input]->getOutputAvailable(numOutputs - 1); };
        const bool reading = numOutputs > 0 && alignment.begin(numChannels, numSamples, ready);

        for (int inChannel = 0; reading && inChannel < numChannels; ++inChannel)
        {
            const auto now = alignment.read(inChannel, ready(inChannel), numSamples, inputPushed[(size_t)inChannel].gap);

            // Loop over all output channels
            for (int outChannel = 0; outChannel < numOutputs; ++outChannel)
            {
                auto* outputData = bufferToFill.buffer->getWritePointer(outChannel, bufferToFill.startSample);
                auto* tempData = tempBuffer.getWritePointer(0);

                for (int left = now.skip; left > 0; left -= juce::jmin(left, numSamples))
                    inputProcessors[inChannel]->pullOutput(outChannel, tempData, juce::jmin(left, numSamples));

                if (! now.play)
                    continue;

                // Pull processed data from this input processor for this output channel
                int samplesRead = inputProcessors[inChannel]->pullOutput(outChannel, tempData, numSamples);

                // Sum into output channel
                for (int i = 0; i < samplesRead; ++i)
                {
                    outputData[i] += tempData[i];
                }
            }
        }

        // Step 4: Run output level detection if enabled
        if (outputMeteringEnabled.load(std::memory_order_relaxed))
        {
            int numOutputs = juce::jmin(numOutputChannels, totalChannels, (int)outputDetectors.size());
            for (int outChannel = 0; outChannel < numOutputs; ++outChannel)
            {
                auto* outputData = bufferToFill.buffer->getReadPointer(outChannel, bufferToFill.startSample);
                for (int i = 0; i < numSamples; ++i)
                {
                    outputDetectors[outChannel]->processSample(outputData[i]);
                }
            }
        }
    }

    void setProcessingEnabled(bool enabled)
    {
        for (auto& processor : inputProcessors)
            processor->setProcessingEnabled(enabled);
    }

    void releaseResources()
    {
        for (auto& processor : inputProcessors)
        {
            processor->stopThread(1000);
            processor->reset();
        }
    }

    void clear()
    {
        inputProcessors.clear();
    }

    bool isEmpty() const
    {
        return inputProcessors.empty();
    }

    size_t getNumProcessors() const
    {
        return inputProcessors.size();
    }

    float getCpuUsagePercent(size_t index) const
    {
        if (index < inputProcessors.size())
            return inputProcessors[index]->getCpuUsagePercent();
        return 0.0f;
    }

    float getProcessingTimeMicroseconds(size_t index) const
    {
        if (index < inputProcessors.size())
            return inputProcessors[index]->getProcessingTimeMicroseconds();
        return 0.0f;
    }

    // === Live Source Tamer accessors ===

    float getPeakGainReduction(size_t inputIndex) const
    {
        if (inputIndex < inputProcessors.size())
            return inputProcessors[inputIndex]->getLSPeakGainReduction();
        return 1.0f;
    }

    float getSlowGainReduction(size_t inputIndex) const
    {
        if (inputIndex < inputProcessors.size())
            return inputProcessors[inputIndex]->getLSSlowGainReduction();
        return 1.0f;
    }

    // Get short peak level in dB (5ms hold for AutomOtion triggering)
    float getShortPeakLevelDb(size_t inputIndex) const
    {
        if (inputIndex < inputProcessors.size())
            return inputProcessors[inputIndex]->getShortPeakLevelDb();
        return -200.0f;
    }

    // Get RMS level in dB (200ms window)
    float getRmsLevelDb(size_t inputIndex) const
    {
        if (inputIndex < inputProcessors.size())
            return inputProcessors[inputIndex]->getRmsLevelDb();
        return -200.0f;
    }

    void setLSParameters(size_t inputIndex, float peakThreshDb, float peakRatio,
                         float slowThreshDb, float slowRatio)
    {
        if (inputIndex < inputProcessors.size())
            inputProcessors[inputIndex]->setLSParameters(peakThreshDb, peakRatio,
                                                          slowThreshDb, slowRatio);
    }

    // === Floor Reflection parameter setters ===

    void setFRFilterParams(size_t inputIndex,
                           bool lowCutActive, float lowCutFreq,
                           bool highShelfActive, float highShelfFreq,
                           float highShelfGain, float highShelfSlope)
    {
        if (inputIndex < inputProcessors.size())
            inputProcessors[inputIndex]->setFRFilterParams(lowCutActive, lowCutFreq,
                                                            highShelfActive, highShelfFreq,
                                                            highShelfGain, highShelfSlope);
    }

    void setFRDiffusion(size_t inputIndex, float diffusionPercent)
    {
        if (inputIndex < inputProcessors.size())
            inputProcessors[inputIndex]->setFRDiffusion(diffusionPercent);
    }

    // === Output Level Metering ===

    void setOutputMeteringEnabled(bool enabled)
    {
        outputMeteringEnabled.store(enabled, std::memory_order_relaxed);
    }

    bool isOutputMeteringEnabled() const
    {
        return outputMeteringEnabled.load(std::memory_order_relaxed);
    }

    float getOutputPeakLevelDb(size_t outputIndex) const
    {
        if (outputIndex < outputDetectors.size())
            return outputDetectors[outputIndex]->getPeakLevelDb();
        return -200.0f;
    }

    float getOutputRmsLevelDb(size_t outputIndex) const
    {
        if (outputIndex < outputDetectors.size())
            return outputDetectors[outputIndex]->getRmsLevelDb();
        return -200.0f;
    }

    // Get input peak level in dB (for metering - delegates to processor's LiveSourceLevelDetector)
    float getInputPeakLevelDb(size_t inputIndex) const
    {
        if (inputIndex < inputProcessors.size())
            return inputProcessors[inputIndex]->getPeakLevelDb();
        return -200.0f;
    }

    // Get input RMS level in dB (for metering - delegates to processor's LiveSourceLevelDetector)
    float getInputRmsLevelDb(size_t inputIndex) const
    {
        if (inputIndex < inputProcessors.size())
            return inputProcessors[inputIndex]->getRmsLevelDb();
        return -200.0f;
    }

    size_t getNumOutputDetectors() const
    {
        return outputDetectors.size();
    }

private:
    std::vector<std::unique_ptr<InputBufferProcessor>> inputProcessors;
    std::vector<std::unique_ptr<OutputLevelDetector>> outputDetectors;
    std::atomic<bool> outputMeteringEnabled{false};
    int cachedNumOutputs = 0;
    WorkerAlignment alignment;
    struct Pushed { std::uint32_t taken = 0; WorkerAlignment::Gap gap; };
    std::vector<Pushed> inputPushed;       // per input; audio callback only
    juce::AudioBuffer<float> tempBuffer;   // audio callback only
    double cachedSampleRate = 48000.0;
    int cachedBlockSize = 512;
    AudioWorkgroupCoordinator* workgroupCoordinator = nullptr;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(InputBufferAlgorithm)
};

} // namespace spatcore::wfs

// Extraction-compat alias — app code migrates to qualified names later.
using spatcore::wfs::InputBufferAlgorithm;
