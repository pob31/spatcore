#pragma once

#include <juce_core/juce_core.h>
#include <juce_events/juce_events.h>
#include "OscTransportTypes.h"

#include <algorithm>
#include <atomic>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace spatcore::control::osc
{

/**
 * OSCIngestQueue
 *
 * Sits between the OSC receiver threads (UDP and TCP) and the
 * MessageManager dispatch path. Two responsibilities:
 *
 *  1. Coalesce hot per-(address, channel) parameter updates so that a
 *     flood of e.g. `/wfs/input/positionX 7 ...` messages collapses to
 *     a single ValueTree write per drain tick instead of a separate
 *     callAsync per UDP datagram.
 *
 *  2. Bound the queue depth for non-coalesceable messages (bundles,
 *     cluster gestures, ADM, handshake) so that an adversarial or
 *     misbehaving client cannot starve the GUI thread.
 *
 * Both protect against the failure mode where each UDP packet creates
 * a `juce::MessageManager::callAsync` lambda holding a MemoryBlock +
 * String, the queue grows unboundedly under flood, and the GUI freezes.
 *
 * Everything drains in one order, the order of arrival - a coalesced value
 * at its newest arrival - so a command never overtakes the values sent
 * ahead of it, whichever of the two paths each took.
 *
 * The queue owns only the generic machinery (coalesce map + bounded
 * FIFO + timed drain + OSC 1.0 wire parsing). WHICH addresses coalesce
 * and how the coalescing key is derived is app dialect, injected at
 * construction as a Classifier (core-boundary-proposal-control.md §2).
 *
 * Thread model:
 *  - `push(...)` is called on receiver threads (UDP socket thread,
 *    each TCP client thread).
 *  - The drain runs on the MessageManager thread at a fixed Timer
 *    cadence, swaps the maps under lock, then iterates and calls the
 *    dispatch callback per item.
 */
class OSCIngestQueue : private juce::Timer
{
public:
    /** One coalesceable address family. */
    struct CoalesceRule
    {
        /** OSC address prefix, e.g. "/wfs/input/". An inbound message
         *  whose address starts with this prefix is coalesced. */
        juce::String prefix;

        /** Convention: true means the first int32 argument is the
         *  channel id and the coalesce key is "<address>|<channel>"
         *  (per-channel parameters). false means the family carries no
         *  channel id and the key is the full address (global config
         *  parameters). */
        bool firstInt32IsChannel = true;
    };

    /** App-injected classification state: the coalescing-prefix set
     *  plus the key-derivation conventions the app's dialect uses. */
    struct Classifier
    {
        std::vector<CoalesceRule> rules;

        /** Convention: when true, a digit immediately after a
         *  per-channel prefix (the OSCQuery short form, e.g.
         *  "/wfs/input/7/positionX") bypasses coalescing and goes
         *  through the FIFO path uncanonicalised. */
        bool digitAfterPrefixBypasses = true;

        /** Exact addresses that never coalesce, even under a matching
         *  prefix: families whose messages mean more than "the latest
         *  value of this channel", such as an edit to one element of a
         *  per-channel list, where two quick writes to one channel are
         *  two different edits. They take the FIFO path, in arrival
         *  order. */
        std::vector<juce::String> bypassAddresses;

        /** Exact addresses, under a per-channel prefix, whose SECOND
         *  argument is a sub-index (an EQ band): the key is
         *  "<address>|<channel>|<index>", so quick writes to two bands of
         *  one channel both survive. A message whose second argument is
         *  not an int32 takes the FIFO path. */
        std::vector<juce::String> subIndexedAddresses;

        /** Exact addresses of commands that READ values (a start), sent alone
         *  or inside a bundle. What is
         *  queued when one arrives stays queued: a later write to the same
         *  key waits behind the command instead of replacing the value the
         *  command was sent to use. */
        std::vector<juce::String> barrierAddresses;

        /** Words that make a per-channel message a STEP from the current value
            when they are its second argument ("inc", "dec"; any case). Two
            steps are two edits, so they never coalesce. */
        std::vector<juce::String> stepWords;
    };

    using DispatchFn = std::function<void (const juce::MemoryBlock& data,
                                            const juce::String& senderIP,
                                            int port,
                                            ConnectionMode transport)>;

    /** Logging helper for the periodic "queue full" rejected entry.
     *  Called on the MessageManager thread. */
    using DropReportFn = std::function<void (uint64_t totalDropped,
                                              ConnectionMode transport)>;

    explicit OSCIngestQueue (Classifier classifierIn);
    ~OSCIngestQueue() override;

    void setDispatch (DispatchFn fn)         { dispatch  = std::move (fn); }
    void setDropReport (DropReportFn fn)     { dropReport = std::move (fn); }

    /** Receiver-thread entry point. Takes the bytes from the wire and
     *  classifies them: per-channel parameter updates go into the
     *  coalesce map (newest-wins per key), everything else goes into
     *  the bounded FIFO. Either path is dropped if the corresponding
     *  cap is exceeded. */
    void push (juce::MemoryBlock data,
               juce::String senderIP,
               int port,
               ConnectionMode transport,
               int senderPort = 0);

    /** While an item is being dispatched, the port it was sent FROM (0 when
     *  the receiver did not say, and outside a dispatch): with the address it
     *  tells two programs on one computer apart. For the dispatching thread. */
    int getDispatchingSenderPort() const noexcept { return dispatchingSenderPort; }

    /** Counters for diagnostics. */
    uint64_t getDroppedTotal()      const noexcept { return droppedTotal.load(); }
    uint64_t getCoalescedTotal()    const noexcept { return coalescedTotal.load(); }
    uint64_t getDispatchedTotal()   const noexcept { return dispatchedTotal.load(); }

    /** Tunables (at-runtime). The defaults are conservative for debug
     *  builds; release builds can typically handle higher caps. */
    void setMaxItemsPerTick (int n)    { maxItemsPerTick.store (juce::jmax (1, n)); }
    void setDrainIntervalMs (int ms);
    int  getMaxItemsPerTick() const    { return maxItemsPerTick.load(); }

    /** How many non-coalesceable items may wait. 256 by default; a
     *  queue that takes whole snapshots - a show controller firing a
     *  cue of thousands of messages, paced at its device's limit - wants
     *  more. Never less than one. */
    void   setFifoCap (size_t n)       { fifoCap.store (std::max (size_t { 1 }, n)); }
    size_t getFifoCap() const          { return fifoCap.load(); }

    /** How long one drain tick may dispatch for, in milliseconds, on
     *  top of the item cap: the drain stops at whichever comes first,
     *  so a high item cap cannot hold the message thread. 0 (the
     *  default) is no time bound - the item cap alone, as before. */
    void   setDrainBudgetMs (double ms) { drainBudgetMs.store (juce::jmax (0.0, ms)); }

    /** One drain tick, now, on the calling thread - what the timer does
     *  every interval. For a test, which has no message loop to run. */
    void drainNow() { drainBatch(); }

private:
    struct IngestItem
    {
        juce::MemoryBlock data;
        juce::String      senderIP;
        int               port = 0;
        int               senderPort = 0;
        ConnectionMode    transport = ConnectionMode::UDP;
        juce::String      key;   // coalesce key; empty for a FIFO item
    };

    /** Precomputed byte-comparable form of a CoalesceRule (built once
     *  at construction so the receiver-thread hot path is a memcmp). */
    struct Rule
    {
        std::string prefix;
        int         len = 0;
        bool        perChannel = true;
    };

    /** Cheap address + first-int32 extraction directly off the
     *  datagram bytes, matched against the injected rules. Returns
     *  true if the datagram should be coalesced; outKey is set to the
     *  coalesce key. Returns false for unparseable, bundles, or
     *  non-coalesceable addresses, in which case the caller routes to
     *  the FIFO. */
    /** True for a barrier command, and for a bundle that holds one. */
    bool holdsABarrier (const char* data, int dataSize) const noexcept;

    bool tryClassify (const char* data, int dataSize,
                      juce::String& outKey) const;

    /** Whether the datagram's address is exactly one of these. */
    static bool addressIsOneOf (const std::vector<std::string>& addresses,
                                const char* data, int dataSize) noexcept;

    void timerCallback() override;
    void drainBatch();

    std::vector<Rule>        rules;
    std::vector<std::string> bypassAddresses;
    std::vector<std::string> subIndexedAddresses;
    std::vector<std::string> barrierAddresses;
    std::vector<std::string> stepWords;
    bool                     digitAfterPrefixBypasses = true;

    juce::CriticalSection                            lock;
    std::map<uint64_t, IngestItem>                   coalesced;       // by arrival
    std::unordered_map<juce::String, uint64_t>       coalescedByKey;  // key -> the arrival a newer value replaces
    std::deque<std::pair<uint64_t, IngestItem>>      fifo;            // with its arrival
    uint64_t                                         nextArrival = 0;

    std::atomic<uint64_t> droppedTotal     { 0 };
    std::atomic<uint64_t> coalescedTotal   { 0 };
    std::atomic<uint64_t> dispatchedTotal  { 0 };
    uint64_t              droppedSinceLastReport = 0;
    ConnectionMode        lastDropTransport      = ConnectionMode::UDP;
    double                lastDropReportMs       = 0.0;

    DispatchFn   dispatch;
    int          dispatchingSenderPort = 0;
    DropReportFn dropReport;
    std::atomic<int> maxItemsPerTick { 32 };
    std::atomic<size_t> fifoCap { 256 };
    std::atomic<double> drainBudgetMs { 0.0 };

    // Caps tuned for WFS-DIY's parameter cardinality:
    //  - ~50 user-visible per-channel parameters x 64 channels = 3200
    //    distinct keys. 4096 leaves headroom.
    //  - 256 FIFO slots cover bundle/handshake/cluster traffic for
    //    ~1 s at the rates we've observed in normal use.
    static constexpr size_t   kCoalesceCap    = 4096;
    static constexpr uint64_t kDropLogEvery   = 1000;

    // A drop is reported at once, then at most once a second while drops
    // continue - or every kDropLogEvery, whichever is sooner. Reported only
    // every thousand, a burst that lost a few hundred messages left no
    // trace anywhere.
    static constexpr double   kDropReportIntervalMs = 1000.0;

    // Drain cadence: 60 Hz gives the GUI thread ~16 ms idle slices
    // between batches. At realistic OSC traffic rates this is well
    // below human-perceptible parameter latency.
    static constexpr int kDrainIntervalMs = 16;

    // Default hard cap on items processed per Timer tick. Initialised
    // into the `maxItemsPerTick` atomic above. Tunable at runtime via
    // `setMaxItemsPerTick`. Default of 8 (× 60 Hz ≈ 480 dispatches/s)
    // is conservative for debug builds on modest hardware; release
    // builds can typically run higher.

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (OSCIngestQueue)
};

} // namespace spatcore::control::osc
