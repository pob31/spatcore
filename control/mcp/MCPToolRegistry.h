#pragma once

#include <juce_core/juce_core.h>
#include <functional>
#include "MCPChangeRecords.h"

namespace spatcore::control::mcp
{

/** Tier-marker suffixes appended to a tool's description so the model
    can decide upfront whether a call needs operator confirmation. The
    `_meta.tier` field is also surfaced on each tool entry, but most MCP
    clients don't pass `_meta` to the model — only `name`, `description`,
    and `inputSchema`. Without baking the tier into the description, the
    model has to either probe the tool or call mcp_describe_parameters
    for every write it considers. ASCII-only on purpose (juce::String's
    `const char*` ctor asserts on non-ASCII bytes in debug). The same
    text is duplicated in tools/generate_mcp_tools.py — keep the two
    surfaces textually identical. */
inline constexpr const char* kTier2DescriptionSuffix =
    " [TIER 2: needs a confirm-token round trip OR an open Tier-2 "
    "auto-confirm / safety-gate window.]";

inline constexpr const char* kTier3DescriptionSuffix =
    " [TIER 3: destructive - refused unless the operator's safety gate "
    "is open; with the gate open, executes immediately.]";

/** Outcome of a tool invocation, before serialization to JSON-RPC envelope. */
struct ToolResult
{
    bool success = false;
    juce::var value;        // tool-specific payload on success
    juce::String errorCode; // populated when success == false
    juce::String errorMessage;

    static ToolResult ok (juce::var v = {})           { return { true, std::move (v), {}, {} }; }
    static ToolResult error (juce::String code, juce::String msg)
    {
        return { false, {}, std::move (code), std::move (msg) };
    }
};

/** Per-tool descriptor + handler. Handlers always run on the JUCE message
    thread (the dispatcher hops there inside an OriginTagScope of MCP).

    State-modifying tools should set `modifiesState = true` and populate
    the optional `record` parameter passed to the handler — at minimum
    `operatorDescription`, `affectedParameters`, `affectedGroups`,
    `beforeState`, `afterState`. Read-only tools can ignore `record`. */
struct ToolDescriptor
{
    juce::String name;
    juce::String description;
    juce::var inputSchema;       // JSON-Schema object, exposed via tools/list
    bool modifiesState = false;  // drives change-record capture in dispatcher

    /** Phase 6 tier:
          1 = low-risk, executes immediately;
          2 = medium-risk, requires a confirmation token (two-step call);
          3 = destructive, requires confirmation AND an open safety gate.
        Auto-generated tools inherit their tier from generated_tools.json
        ("tier" field); hand-written tools should set this explicitly.
        Defaults to 1 to avoid silently gating tools whose author forgot
        to classify them. */
    int tier = 1;

    /** Optional: the tier of one call, from its arguments, for a tool that is
        harmless in most of its forms and not in one of them (a mute macro that
        can also mute everything). It raises `tier` and never lowers it. Called
        on the thread the request came in on, before any handler: it may look
        at the arguments only, not at the app's state. The tool's schema must
        declare `confirm`. */
    std::function<int (const juce::var& args)> tierForArgs;

    /** Whether the tool appears in tools/list.

        False means "callable but not advertised": tools/call still
        resolves the name normally, it just doesn't consume catalog space.
        This exists for large auto-generated tool families where listing
        every entry would swamp a model's context — the app is expected to
        provide another way to discover them (a parameter registry that
        names the owning tool, say). Defaults to true so a tool is never
        hidden by accident. */
    bool listable = true;

    std::function<ToolResult (const juce::var& args, ChangeRecord* record)> handler;
};

/** Registry of tools the MCP server exposes. Block 5 fills this with the
    five hand-written Phase 1 tools and the three undo stubs; Phase 2 layers
    auto-generated tools on top. */
class MCPToolRegistry
{
public:
    MCPToolRegistry() = default;

    void registerTool (ToolDescriptor descriptor);

    /** Returns nullptr if no tool with that name is registered. */
    const ToolDescriptor* find (const juce::String& name) const;

    /** Snapshot of all registered descriptors (for tools/list responses). */
    const std::vector<ToolDescriptor>& all() const noexcept { return tools; }

    int size() const noexcept { return static_cast<int> (tools.size()); }

    /** Puts another handler in the place of each one `wrap` returns one for:
        what an app wants looked at before a family of tools runs. After the
        registration, before the server starts. */
    template <typename Wrap>
    void wrapHandlers (Wrap&& wrap)
    {
        for (auto& tool : tools)
            if (auto wrapped = wrap (std::as_const (tool)))
                tool.handler = std::move (wrapped);
    }

private:
    std::vector<ToolDescriptor> tools;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (MCPToolRegistry)
};

} // namespace spatcore::control::mcp
