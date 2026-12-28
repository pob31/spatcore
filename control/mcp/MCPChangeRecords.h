#pragma once

#include <juce_core/juce_core.h>
#include <juce_data_structures/juce_data_structures.h>
#include <deque>
#include "../osc/OscTransportTypes.h"

namespace spatcore::control::mcp
{

/** Identifies a parameter group as "(channel_id, group_name)".
    For per-channel parameters channelId is 1-based; for global parameters
    use channelId == 0. The group_name is the CSV Section column,
    normalized to drop coordinate-mode suffixes. Used by Phase 5 undo to
    chase dependency chains across records. */
struct AffectedGroup
{
    int channelId = 0;
    juce::String groupName;

    bool operator== (const AffectedGroup& other) const noexcept
    {
        return channelId == other.channelId && groupName == other.groupName;
    }
};

/** One slice of a multi-channel batch write. The legacy single-channel
    record uses the top-level `beforeState` / `afterState` and a single
    `affectedGroups` entry to identify the channel; that path can't
    represent a batch like "set outputOrientation on outputs 1..12"
    because every write would land on the same channel index.

    A batch tool fills `subWrites` instead. Each entry carries its own
    channel + EQ-band coordinates and its own before/after payload, and
    the parent ChangeRecord's `affectedGroups` is the union of every
    entry's (channel, group) pair so the existing dependency-aware undo
    chain (`groupsIntersect`) treats the batch as one unit. */
struct ChangeSubWrite
{
    int channelIndex = -1;   // -1 for global; 0-based for per-channel

    /** Permanent channel NUMBER this sub-write named, for scopes where the
        number is not the slot position; 0 when the write is global or its
        scope addresses channels by dense slot (output / reverb / cluster).
        `channelIndex` is the slot as it stood when the batch was applied, and
        a reorder or a delete before the undo moves the channel out from under
        it, so a scope with permanent numbers must be re-resolved from this
        number at reversal time instead of trusting the stored slot. */
    int channelNumber = 0;

    int bandIndex    = -1;   // -1 for non-EQ; 0-based for output-EQ
    juce::var beforeState;   // {paramId: oldValue}
    juce::var afterState;    // {paramId: newValue}

    /** When valid, the write is of these properties of this very node, and goes
        back as it stands: no coordinates to resolve, and none of the rules a
        write by name runs. A value of void is a property that was not there. */
    juce::ValueTree node;
};

/** One entry in the AI change-record ring buffer.

    Tier-1-success and tier-2-confirmed-execution tool calls produce a
    record. Read-only tool calls (session.get_state, snapshot.list, etc.)
    do NOT — there is nothing to undo. Block 4 captures the envelope and
    timing; Block 5's hand-written tools populate the affected fields;
    Phase 5's undo system reads the buffer back. */
struct ChangeRecord
{
    /** Tells a record from all others, also from one of the same millisecond.
        Given when it is filed. */
    juce::int64 serial = 0;

    juce::Time timestamp;
    juce::String toolName;
    juce::var arguments;                       // JSON object the AI passed in
    juce::String operatorDescription;          // human-readable, surfaced in toast
    juce::StringArray affectedParameters;      // parameter variable names
    std::vector<AffectedGroup> affectedGroups; // (channel_id, group_name)
    juce::var beforeState;                     // JSON object: paramName → value
    juce::var afterState;                      // JSON object: paramName → value
    spatcore::control::osc::OriginTag origin
        = spatcore::control::osc::OriginTag::MCP;  // always MCP for these records

    /** Batch payload. Empty for single-channel records (the legacy
        path); non-empty when the tool wrote to several channels in one
        call. When non-empty, the undo engine ignores beforeState /
        afterState and walks subWrites instead. */
    std::vector<ChangeSubWrite> subWrites;

    /** Set by MCPUndoEngine::undoByIndex when a record is part of a multi-
        record reversal chain (target + dependents). All chain members
        share the same id. 0 means "solo" — undone individually, redone
        individually. Lets MCPUndoEngine::redoLast re-apply a chain
        atomically by popping all consecutive records with the same id. */
    int redoBatchId = 0;

    /** Phase 5b Block 4: set true when a non-MCP origin writes a value
        DIFFERENT from this record's `afterState` to one of its
        affected_parameters. Tells Phase 5c's toast overlay to drop the
        row from the active-undo affordance — the operator has already
        overridden the AI's effect, so offering to "undo" would just
        reverse the operator's correction. The record stays in the
        queryable history (mcp.get_ai_change_history still returns it);
        only its toast presence goes away. */
    bool isSelfCorrected = false;

    /** False for records that document an action which cannot be reversed
        — writing files to disk being the motivating case. Such a record
        still belongs in the history (the operator should be able to see
        that the AI saved their session), but the undo engine must step
        over it rather than attempt a revert, and it must not invalidate
        redo history. Defaults to true: a record is undoable unless the
        tool that produced it says otherwise. */
    bool undoable = true;
};

/** Thread-safe ring buffer of AI change records. Capacity is fixed at
    construction; pushing past capacity drops the oldest entry. Phase 1
    populates this; Phase 5 surfaces the undo overlay + keyboard
    shortcuts on top. The size cap (100 by default) tracks the spec. */
class MCPChangeRecordBuffer
{
public:
    static constexpr int kDefaultCapacity = 100;

    explicit MCPChangeRecordBuffer (int capacity = kDefaultCapacity);

    /** Append a record, dropping the oldest entry if the buffer is full. */
    void push (ChangeRecord record);

    /** Pop the most-recent record into `out`. Returns false if the buffer is
        empty. Used by the undo engine to drain a record onto the redo stack. */
    bool popBack (ChangeRecord& out);

    /** Copy the record at the given index (0 = oldest, size-1 = newest) into
        `out`. Returns false if the index is out of range. */
    bool peekAt (int index, ChangeRecord& out) const;

    /** Remove the record at the given index, copying it into `out`. Used by
        targeted-undo dependency chasing (Phase 5a Block 2). Returns false if
        the index is out of range. */
    bool removeAt (int index, ChangeRecord& out);

    /** Put a record back at the index it was removed from. Past the end it goes
        last; a full buffer drops its oldest entry. */
    void insertAt (int index, ChangeRecord record);

    /** Snapshot of the last `n` records (most recent last). Pass -1 for all.
        `firstIndex` receives the index of the first one, for a caller that
        names records by index: read under the same lock. */
    std::vector<ChangeRecord> getRecent (int n = -1, int* firstIndex = nullptr) const;

    /** Clear `undoable` on every record the predicate picks, and return how
        many there were: what they name is no longer what they wrote to. */
    int markNotUndoable (std::function<bool (const ChangeRecord&)> predicate);

    /** Visit records newest → oldest under the buffer's internal lock,
        stopping when the visitor returns false. Used by the undo listener
        to find the most-recent record touching a given parameter without
        copying the entire buffer (was a hot path under slider drags).
        The visitor must NOT mutate the buffer or call any other method
        on it (the lock is non-recursive). */
    void forEachReverseChronological (std::function<bool (const ChangeRecord&)> visitor) const;

    /** Phase 5b Block 4: mutate matching records' isSelfCorrected flag
        in-place under lock. Used by the engine's ValueTree listener when
        a non-MCP origin writes a different value than the AI's last
        write to a parameter the record touched. Returns the number of
        records mutated. */
    int markMatchingAsSelfCorrected (std::function<bool (const ChangeRecord&)> predicate);

    /** Current count of stored records. */
    int size() const noexcept;

    int capacity() const noexcept { return cap; }

    /** Remove every record. Used by Phase 5 redo-stack reset on new actions. */
    void clear();

private:
    int cap;
    std::deque<ChangeRecord> records;
    mutable juce::CriticalSection lock;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (MCPChangeRecordBuffer)
};

} // namespace spatcore::control::mcp
