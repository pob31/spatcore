#pragma once

#include <juce_core/juce_core.h>
#include <cstdint>
#include <vector>

namespace spatcore::wfs {

//==============================================================================
/**
    Keeps the outputs of the renderer's worker threads together in time.

    Each worker fills rings of its own, and the callback empties them. Reading
    whatever is there lets a worker that is late once stay late: the block it
    missed was played as silence, but still arrives, and everything after it
    plays a block behind the other workers for good. A speaker a block out is
    metres out of place.

    So all of them are read at one position. The callback asks once per block,
    with what every worker has ready:

      - all on time: read;
      - one late: every ring waits for a block, once. All of them are then a
        little later, still together, and a worker that needs the time has it;
      - late again after that: that worker alone is silent, and what it missed
        is thrown away when it arrives.

    Audio callback only, except prepare(). Positions are counted in samples,
    modulo 2^32: only their differences are used.
*/
class WorkerAlignment
{
public:
    static constexpr int workerBlock = 64;

    /** Samples of silence each ring starts with: the block being rendered while
        the callback reads, and what the workers' own block size holds back. */
    static int headStart (int blockSize) noexcept
    {
        return blockSize + (blockSize % workerBlock != 0 ? workerBlock : 0);
    }

    /** Room for the backlog of a worker that was held up until its input ring
        was full, and for the blocks that arrive while it catches up. */
    static int outputRingSize (int blockSize) noexcept { return juce::jmax (blockSize, workerBlock) * 6; }

    /** Input a worker never saw: its ring was full, or overwritten. */
    struct Gap
    {
        std::uint32_t at = 0;     // samples the worker rendered before the last gap
        std::uint32_t lost = 0;   // samples missing, in all the gaps so far
    };

    void prepare (int numWorkers, int blockSize)
    {
        workers.assign ((size_t) juce::jmax (0, numWorkers), {});
        primed = (std::uint32_t) headStart (blockSize);
        position = next = 0;
        waited = false;
    }

    /** One block is about to be read.
        @param ready   (int worker) -> samples in the last ring it fills
        @return false: nobody reads this block, it is silent */
    template <typename Ready>
    bool begin (int numWorkers, int numSamples, Ready&& ready)
    {
        for (int w = 0; w < numWorkers && ! waited; ++w)
            if (ready (w) < numSamples)
            {
                waited = true;
                return false;
            }

        position = next;
        next += (std::uint32_t) numSamples;
        return true;
    }

    struct Read
    {
        int skip = 0;        // samples to throw away
        bool play = false;   // then read the block; otherwise the worker is silent
    };

    /** After begin() said yes, once per worker. */
    Read read (int worker, int available, int numSamples, Gap gap) noexcept
    {
        auto& w = workers[(size_t) worker];
        Read result;

        // What was rendered before a gap goes first, all of it: a worker that
        // lost input is further behind than its rings are long.
        if (gap.lost != w.lost)
        {
            const int before = (int) (primed + gap.at - w.taken);
            result.skip = juce::jlimit (0, available, before);
            w.taken += (std::uint32_t) result.skip;
            if (result.skip < before)
                return result;
            w.lost = gap.lost;
        }

        const int late = (int) (position - (w.taken + w.lost));
        if (late < 0)
            return result;   // the next sample there is belongs to a later block

        const int skip = juce::jmin (available - result.skip, late);
        result.skip += skip;
        w.taken += (std::uint32_t) skip;

        if (skip == late && available - result.skip >= numSamples)
        {
            result.play = true;
            w.taken += (std::uint32_t) numSamples;
        }
        return result;
    }

private:
    struct Worker
    {
        std::uint32_t taken = 0;   // samples read off its rings, the head start included
        std::uint32_t lost = 0;    // of its gaps, those the read position is past
    };

    std::vector<Worker> workers;
    std::uint32_t primed = 0;
    std::uint32_t position = 0, next = 0;   // of the block being read, and of the one after
    bool waited = false;
};

} // namespace spatcore::wfs
