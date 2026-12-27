#include "OSCIngestQueue.h"
#include "NetworkStringUtils.h"

#include <cstring>
#include <utility>

namespace spatcore::control::osc
{

OSCIngestQueue::OSCIngestQueue (Classifier classifierIn)
    : digitAfterPrefixBypasses (classifierIn.digitAfterPrefixBypasses)
{
    // Precompute the byte-comparable rule table once so tryClassify on
    // the receiver threads is a bounds check + memcmp per rule.
    rules.reserve (classifierIn.rules.size());
    for (const auto& r : classifierIn.rules)
    {
        Rule rule;
        rule.prefix     = r.prefix.toStdString();
        rule.len        = static_cast<int> (rule.prefix.size());
        rule.perChannel = r.firstInt32IsChannel;
        if (rule.len > 0)
            rules.push_back (std::move (rule));
    }

    for (const auto& address : classifierIn.bypassAddresses)
        if (address.isNotEmpty())
            bypassAddresses.push_back (address.toStdString());

    for (const auto& address : classifierIn.subIndexedAddresses)
        if (address.isNotEmpty())
            subIndexedAddresses.push_back (address.toStdString());

    for (const auto& address : classifierIn.barrierAddresses)
        if (address.isNotEmpty())
            barrierAddresses.push_back (address.toStdString());

    for (const auto& word : classifierIn.stepWords)
        if (word.isNotEmpty())
            stepWords.push_back (word.toLowerCase().toStdString());

    // Drain at a fixed cadence on the MessageManager thread. This
    // guarantees the GUI gets idle slices between batches, which
    // callAsync-on-demand draining cannot (each call piles onto the MM
    // queue and starves paint/input under flood).
    startTimer (kDrainIntervalMs);
}

OSCIngestQueue::~OSCIngestQueue()
{
    stopTimer();
}

void OSCIngestQueue::timerCallback()
{
    drainBatch();
}

void OSCIngestQueue::setDrainIntervalMs (int ms)
{
    startTimer (juce::jmax (1, ms));
}

namespace
{
    // Round up to next 4-byte boundary (OSC alignment).
    inline int alignTo4 (int v) noexcept { return (v + 3) & ~3; }

    inline int readBigEndianInt32 (const char* p) noexcept
    {
        const uint32_t bits = (static_cast<uint32_t> (static_cast<uint8_t> (p[0])) << 24)
                            | (static_cast<uint32_t> (static_cast<uint8_t> (p[1])) << 16)
                            | (static_cast<uint32_t> (static_cast<uint8_t> (p[2])) <<  8)
                            |  static_cast<uint32_t> (static_cast<uint8_t> (p[3]));
        return static_cast<int32_t> (bits);
    }
}

bool OSCIngestQueue::addressIsOneOf (const std::vector<std::string>& addresses,
                                      const char* data, int dataSize) noexcept
{
    // The terminating null is compared too, so a longer address is no match.
    for (const auto& a : addresses)
        if (static_cast<int> (a.size()) < dataSize && std::memcmp (data, a.c_str(), a.size() + 1) == 0)
            return true;
    return false;
}

bool OSCIngestQueue::holdsABarrier (const char* data, int dataSize) const noexcept
{
    if (dataSize < 8 || std::memcmp (data, "#bundle", 8) != 0)
        return addressIsOneOf (barrierAddresses, data, dataSize);

    // A command sent in a bundle reads the values sent ahead of the bundle too.
    // Every element, nested ones included, starts on a 4-byte boundary; an
    // argument that happens to spell an address only costs a replacement.
    for (int i = 16; i < dataSize; i += 4)
        if (data[i] == '/' && addressIsOneOf (barrierAddresses, data + i, dataSize - i))
            return true;
    return false;
}

bool OSCIngestQueue::tryClassify (const char* data, int dataSize,
                                   juce::String& outKey) const
{
    if (data == nullptr || dataSize <= 0 || data[0] != '/')
        return false;  // not a leading-/-message; bundles fall here too

    // Find end of address (first null within bounds).
    int addrEnd = 0;
    while (addrEnd < dataSize && data[addrEnd] != '\0')
        ++addrEnd;
    if (addrEnd == 0 || addrEnd >= dataSize)
        return false;

    // Addresses the app keeps in arrival order go through the FIFO.
    if (addressIsOneOf (bypassAddresses, data, dataSize))
        return false;

    // Match against the injected prefix set.
    const Rule* matched = nullptr;
    for (const auto& r : rules)
    {
        if (addrEnd >= r.len && std::memcmp (data, r.prefix.data(), (size_t) r.len) == 0)
        {
            matched = &r;
            break;
        }
    }
    if (matched == nullptr)
        return false;

    // OSCQuery short form like /wfs/input/7/positionX has a digit
    // immediately after the prefix. We don't try to canonicalise those
    // here — they go through the FIFO path. (Normalising would mean
    // re-emitting the standard form, which is more work than it saves.)
    if (digitAfterPrefixBypasses
        && matched->perChannel
        && matched->len < addrEnd
        && data[matched->len] >= '0' && data[matched->len] <= '9')
    {
        return false;
    }

    // For channel-less families (e.g. /wfs/config/*) key on the address.
    if (! matched->perChannel)
    {
        outKey = safeStringFromBytes (data, addrEnd);
        if (outKey.isEmpty())
            return false;  // address contained invalid UTF-8 — let FIFO handle it
        return true;
    }

    // Per-channel: read the first int32 arg.
    //   <address>\0... pad to 4 ... ",i...\0... pad to 4 ... <int32>
    const int typeTagStart = alignTo4 (addrEnd + 1);
    if (typeTagStart >= dataSize || data[typeTagStart] != ',')
        return false;

    // First arg type must be 'i' (int32) to extract the channel.
    if (typeTagStart + 1 >= dataSize || data[typeTagStart + 1] != 'i')
        return false;

    // Find end of type-tag string.
    int tagEnd = typeTagStart;
    while (tagEnd < dataSize && data[tagEnd] != '\0')
        ++tagEnd;
    if (tagEnd >= dataSize)
        return false;

    const int argStart = alignTo4 (tagEnd + 1);
    if (argStart + 4 > dataSize)
        return false;

    const int channelId = readBigEndianInt32 (data + argStart);

    // "<channel> inc <amount>": a step from the value as it stands, not a newer
    // version of the last one.
    if (typeTagStart + 2 < tagEnd && data[typeTagStart + 2] == 's')
    {
        const char* text = data + argStart + 4;
        const int room = dataSize - (argStart + 4);
        for (const auto& word : stepWords)
        {
            const int length = static_cast<int> (word.size());
            bool same = length < room && text[length] == '\0';
            for (int i = 0; same && i < length; ++i)
                same = (text[i] >= 'A' && text[i] <= 'Z' ? text[i] + ('a' - 'A') : text[i]) == word[(size_t) i];
            if (same)
                return false;
        }
    }

    const bool hasSubIndex = addressIsOneOf (subIndexedAddresses, data, dataSize);

    // The sub-index is the second argument; the first took four bytes.
    if (hasSubIndex && (typeTagStart + 2 >= tagEnd || data[typeTagStart + 2] != 'i'
                        || argStart + 8 > dataSize))
        return false;

    juce::String addr = safeStringFromBytes (data, addrEnd);
    if (addr.isEmpty())
        return false;
    outKey = addr + "|" + juce::String (channelId);

    // The argument types too: a value and the same value with a fade time are two
    // instructions, "start at -60" and "go to 0 in 3 s", not two versions of one.
    outKey += safeStringFromBytes (data + typeTagStart, tagEnd - typeTagStart);
    if (hasSubIndex)
        outKey += "|" + juce::String (readBigEndianInt32 (data + argStart + 4));
    return true;
}

void OSCIngestQueue::push (juce::MemoryBlock data,
                            juce::String senderIP,
                            int port,
                            ConnectionMode transport,
                            int senderPort)
{
    juce::String coalesceKey;
    const bool coalesceable = tryClassify (
        static_cast<const char*> (data.getData()),
        static_cast<int> (data.getSize()),
        coalesceKey);
    const bool isBarrier = holdsABarrier (static_cast<const char*> (data.getData()),
                                          static_cast<int> (data.getSize()));

    {
        const juce::ScopedLock sl (lock);

        // The values stay where they are in the queue; only the way to
        // replace them goes.
        if (isBarrier)
            coalescedByKey.clear();

        if (coalesceable)
        {
            const auto existing = coalescedByKey.find (coalesceKey);

            if (coalesced.size() >= kCoalesceCap && existing == coalescedByKey.end())
            {
                droppedTotal.fetch_add (1, std::memory_order_relaxed);
                ++droppedSinceLastReport;
                lastDropTransport = transport;
                return;
            }

            // Newest-wins, in the newest one's place in the order.
            const uint64_t arrival = nextArrival++;
            if (existing != coalescedByKey.end())
            {
                coalescedTotal.fetch_add (1, std::memory_order_relaxed);
                coalesced.erase (existing->second);
                existing->second = arrival;
            }
            else
            {
                coalescedByKey.emplace (coalesceKey, arrival);
            }

            IngestItem item;
            item.data      = std::move (data);
            item.senderIP  = std::move (senderIP);
            item.port      = port;
            item.senderPort = senderPort;
            item.transport = transport;
            item.key       = std::move (coalesceKey);
            coalesced.emplace (arrival, std::move (item));
        }
        else
        {
            if (fifo.size() >= fifoCap.load (std::memory_order_relaxed))
            {
                droppedTotal.fetch_add (1, std::memory_order_relaxed);
                ++droppedSinceLastReport;
                lastDropTransport = transport;
                return;
            }

            IngestItem item;
            item.data      = std::move (data);
            item.senderIP  = std::move (senderIP);
            item.port      = port;
            item.senderPort = senderPort;
            item.transport = transport;
            fifo.emplace_back (nextArrival++, std::move (item));
        }
    }

    // No scheduling — the Timer drains at a fixed cadence regardless
    // of arrival rate.
}

void OSCIngestQueue::drainBatch()
{
    // At most maxItemsPerTick items a tick, and - when a budget is set -
    // no longer than drainBudgetMs: whichever comes first. Each item is
    // taken under the lock and dispatched outside it, so the receiver
    // thread keeps pushing and nothing taken is ever put back. Capping the
    // per-tick work is essential - without it, a flood drains for >16 ms
    // and starves the GUI.
    const int    cap     = maxItemsPerTick.load();
    const double budget  = drainBudgetMs.load();
    const double started = juce::Time::getMillisecondCounterHiRes();

    uint64_t       dropsToReport = 0;
    ConnectionMode dropTransport = ConnectionMode::UDP;

    {
        const juce::ScopedLock sl (lock);

        // The first drop at once, then once a second while they go on.
        if (droppedSinceLastReport > 0
            && (lastDropReportMs <= 0.0
                || started - lastDropReportMs >= kDropReportIntervalMs
                || droppedSinceLastReport >= kDropLogEvery))
        {
            dropsToReport = droppedSinceLastReport;
            dropTransport = lastDropTransport;
            droppedSinceLastReport = 0;
            lastDropReportMs = started;
        }
    }

    for (int taken = 0; taken < cap; ++taken)
    {
        IngestItem item;

        {
            const juce::ScopedLock sl (lock);

            // The oldest arrival of the two.
            const auto it = coalesced.begin();
            if (! fifo.empty() && (it == coalesced.end() || fifo.front().first < it->first))
            {
                item = std::move (fifo.front().second);
                fifo.pop_front();
            }
            else if (it != coalesced.end())
            {
                // Its key may belong to a newer value by now, behind a barrier.
                const auto byKey = coalescedByKey.find (it->second.key);
                if (byKey != coalescedByKey.end() && byKey->second == it->first)
                    coalescedByKey.erase (byKey);

                item = std::move (it->second);
                coalesced.erase (it);
            }
            else
            {
                break;
            }
        }

        if (dispatch)
        {
            const juce::ScopedValueSetter<int> from (dispatchingSenderPort, item.senderPort, 0);
            dispatch (item.data, item.senderIP, item.port, item.transport);
            dispatchedTotal.fetch_add (1, std::memory_order_relaxed);
        }

        if (budget > 0.0 && juce::Time::getMillisecondCounterHiRes() - started >= budget)
            break;
    }

    if (dropsToReport > 0 && dropReport)
        dropReport (droppedTotal.load (std::memory_order_relaxed), dropTransport);
}

} // namespace spatcore::control::osc
