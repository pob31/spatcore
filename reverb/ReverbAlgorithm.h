#pragma once

#include <juce_audio_basics/juce_audio_basics.h>
#include <vector>

class AudioParallelFor;

namespace spatcore::reverb {

//==============================================================================
/**
    Parameters shared by all reverb algorithms.
    Set from the 50Hz timer via ReverbEngine::setAlgorithmParameters().
*/
struct AlgorithmParameters
{
    float rt60         = 1.5f;    // Mid-frequency decay time (seconds)
    float rt60LowMult  = 1.3f;   // LF decay multiplier
    float rt60HighMult = 0.5f;   // HF decay multiplier
    float crossoverLow  = 200.0f;  // Low/mid crossover (Hz)
    float crossoverHigh = 4000.0f; // Mid/high crossover (Hz)
    float diffusion    = 0.5f;    // Allpass diffusion amount (0-1)
    float sdnScale     = 1.0f;   // SDN inter-node delay multiplier
    float fdnSize      = 1.0f;   // FDN delay line size multiplier
    float wetLevel     = 1.0f;   // Output level (linear, converted from dB)
};

//==============================================================================
/**
    3D position for a reverb node.
*/
struct NodePosition
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

//==============================================================================
/**
    Abstract base class for reverb algorithm implementations (FDN, SDN, IR).

    Each algorithm receives pre-processed per-node audio and produces
    per-node wet reverb output. The engine handles pre/post processing
    and ring buffer I/O around this interface.
*/
class ReverbAlgorithm
{
public:
    virtual ~ReverbAlgorithm() = default;

    /** Prepare for playback. Allocate all buffers. */
    virtual void prepare (double sampleRate, int maxBlockSize, int numNodes) = 0;

    /** How many samples the engine is given, and asked for, in one go: the
        device's block, at the reverb's rate. Above the engine's own block it
        calls processBlock() that many times back to back, which an asynchronous
        implementation has to be deep enough for. Before prepare(). */
    virtual void setDeviceBlockSize (int) {}

    /** Reset all internal state (delay lines, filters) to silence. */
    virtual void reset() = 0;

    /**
        Process one block of audio.

        @param nodeInputs   Buffer with numNodes channels of pre-processed input.
        @param nodeOutputs  Buffer with numNodes channels for wet output (cleared before call).
        @param numSamples   Number of samples to process in this block.
    */
    virtual void processBlock (const juce::AudioBuffer<float>& nodeInputs,
                               juce::AudioBuffer<float>& nodeOutputs,
                               int numSamples) = 0;

    /** Update algorithm parameters. Called from the engine at control rate. */
    virtual void setParameters (const AlgorithmParameters& params) = 0;

    /** Update node geometry. Called when node count or positions change.
        SDN uses this for inter-node delay calculation. FDN/IR may ignore it. */
    virtual void updateGeometry (const std::vector<NodePosition>& nodes) = 0;

    /** Set a shared thread pool for parallel per-node processing.
        FDN and IR override this; SDN ignores it (inter-node coupling). */
    virtual void setParallelFor (AudioParallelFor*) {}

    /** True once the instance can only produce silence: a GPU that stopped while
        running, or did not come back from a re-prepare. The engine then puts
        the CPU implementation in its place. */
    virtual bool hasFailed() const noexcept { return false; }
    virtual juce::String getFailureReason() const { return {}; }
};

//==============================================================================
/**
    Common interface for IR-convolution algorithm implementations.

    The engine talks to the active IR algorithm (CPU IRAlgorithm or the native
    GPU ReverbIRAlgorithmGPU) through this base so backend selection is a pure
    construction-time choice — no per-implementation casts in ReverbEngine.
*/
class ReverbIRAlgorithmBase : public ReverbAlgorithm
{
public:
    /** Load an IR from a pre-read buffer (the caller does the file I/O). */
    virtual void loadIRFromBuffer (const juce::File& file,
                                   juce::AudioBuffer<float>&& buf,
                                   double fileSampleRate) = 0;

    /** Apply trim (ms from start) and max length (seconds, <=0 = full file)
        to the cached IR — no file I/O. */
    virtual void setIRParameters (float trimMs, float lengthSec) = 0;

    /** Trim leaves at least this much of a file (all of a shorter one). With
        less, what is left is brought up to the level of a whole response: from
        a single sample the reverb gives back what goes in. */
    static constexpr double kShortestIrSeconds = 0.1;

    /** The samples of the file that are played, for a trim and a length (<= 0: to
        the end). The same for the CPU and the GPU. */
    static juce::Range<int> partToPlay (int totalSamples, double rate, float trimMs, float lengthSec)
    {
        const int shortest = juce::jmin (totalSamples, juce::jmax (1, static_cast<int> (std::ceil (kShortestIrSeconds * rate))));
        const double trim = juce::jlimit (0.0, static_cast<double> (totalSamples - shortest), trimMs * 0.001 * rate);
        const int start = static_cast<int> (trim);
        const int left = totalSamples - start;
        const double wanted = lengthSec > 0.0f ? static_cast<double> (lengthSec) * rate : static_cast<double> (left);
        return juce::Range<int>::withStartAndLength (start, static_cast<int> (juce::jlimit (static_cast<double> (shortest),
                                                                                            static_cast<double> (left), wanted)));
    }

    /** The currently loaded IR file. */
    virtual const juce::File& getCurrentIRFile() const = 0;

    /** Duration of the currently loaded IR file in seconds. */
    virtual float getIRFileDuration() const = 0;
};

} // namespace spatcore::reverb

// Extraction-compat aliases — app code migrates to qualified names later.
using spatcore::reverb::AlgorithmParameters;
using spatcore::reverb::NodePosition;
using spatcore::reverb::ReverbAlgorithm;
using spatcore::reverb::ReverbIRAlgorithmBase;
