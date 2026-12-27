#include "MCPDispatcher.h"
#include "../osc/NetworkJson.h"
#include <juce_events/juce_events.h>
#include <algorithm>

namespace spatcore::control::mcp
{

namespace
{
    // JSON-RPC 2.0 standard error codes.
    constexpr int kParseError     = -32700;
    constexpr int kInvalidRequest = -32600;
    constexpr int kMethodNotFound = -32601;
    constexpr int kInvalidParams  = -32602;
    constexpr int kInternalError  = -32603;

    juce::DynamicObject* asObject (const juce::var& v)
    {
        return v.isObject() ? v.getDynamicObject() : nullptr;
    }
}

//==============================================================================
MCPDispatcher::MCPDispatcher (ServerIdentity serverIdentity,
                              MCPToolRegistry& r,
                              MCPChangeRecordBuffer& buf,
                              MCPUndoHooks& undo,
                              MCPResourceRegistry& res,
                              MCPPromptRegistry& prm,
                              MCPTierEnforcement& tier,
                              MCPLogSink& l)
    : identity (std::move (serverIdentity)), registry (r), ringBuffer (buf),
      undoEngine (undo), resources (res), prompts (prm), tierEnforcement (tier),
      mcpLogger (l)
{
}

juce::String MCPDispatcher::handleRequest (const juce::String& body,
                                           const RequestContext& context)
{
    const juce::String& clientIP = context.clientIP;
    const int clientPort = context.clientPort;

    // juce::JSON recurses once per level it opens, so a body of nested
    // brackets would overflow this worker's stack inside the parse. Count
    // the levels first; no MCP request nests anywhere near the limit.
    if (osc::jsonNestsDeeperThan (body, osc::maxNetworkJsonDepth))
    {
        mcpLogger.logError ("Parse error: body nests deeper than "
                            + juce::String (osc::maxNetworkJsonDepth) + " levels");
        return makeJsonRpcError ({}, kParseError,
                                 "Parse error: body nests deeper than "
                                 + juce::String (osc::maxNetworkJsonDepth) + " levels");
    }

    // Parse the body as JSON. Anything that isn't an object → -32700.
    juce::var parsed = juce::JSON::fromString (body);
    auto* obj = asObject (parsed);
    if (obj == nullptr)
    {
        mcpLogger.logError ("Parse error: not a JSON object - " + body.substring (0, 80));
        return makeJsonRpcError ({}, kParseError, "Parse error: body is not a JSON object");
    }

    juce::var id = obj->getProperty ("id");
    juce::String method = obj->getProperty ("method").toString();
    juce::var params = obj->getProperty ("params");

    if (method.isEmpty())
    {
        mcpLogger.logError ("Invalid request: missing 'method' field");
        return makeJsonRpcError (id, kInvalidRequest, "Missing 'method' field");
    }

    mcpLogger.logRequest (method, toCompactJson (params), clientIP, clientPort);

    juce::String response;

    if      (method == "initialize")                response = handleInitialize (id, params);
    else if (method == "notifications/initialized") response = handleInitialized();
    else if (method == "ping")                      response = makeJsonRpcResult (id, juce::var (new juce::DynamicObject()));
    else if (method.startsWith ("notifications/") || ! obj->hasProperty ("id"))
    {
        // A notification is not answered, known or not (JSON-RPC 2.0, 4.1)
    }
    else if (method == "tools/list")                response = handleToolsList (id);
    else if (method == "tools/call")                response = handleToolsCall (id, params);
    else if (method == "resources/list")            response = handleResourcesList (id);
    else if (method == "resources/read")            response = handleResourcesRead (id, params);
    else if (method == "prompts/list")              response = handlePromptsList (id);
    else if (method == "prompts/get")               response = handlePromptsGet (id, params);
    else
    {
        response = makeJsonRpcError (id, kMethodNotFound,
                                     "Method not found: " + method);
    }

    if (response.isNotEmpty())
        mcpLogger.logResponse (method, response, clientIP, clientPort);

    return response;
}

//==============================================================================
// initialize / initialized
//==============================================================================

juce::String MCPDispatcher::handleInitialize (const juce::var& id, const juce::var& params)
{
    // Version negotiation, per the MCP spec: if the client asked for a
    // revision we support, answer with that same revision so it can hold
    // its own behaviour steady. Otherwise answer with our latest and let
    // the client decide whether it can live with it.
    juce::String requestedVersion;
    if (auto* paramsObj = asObject (params))
        requestedVersion = paramsObj->getProperty ("protocolVersion").toString().trim();

    const juce::String negotiatedVersion = protocol::isSupported (requestedVersion)
                                               ? requestedVersion
                                               : juce::String (protocol::kLatest);

    if (requestedVersion.isNotEmpty() && ! protocol::isSupported (requestedVersion))
        mcpLogger.logInfo ("Client requested unsupported protocol revision "
                           + requestedVersion + "; offering " + negotiatedVersion);

    auto serverInfo = std::make_unique<juce::DynamicObject>();
    serverInfo->setProperty ("name",    identity.name);
    serverInfo->setProperty ("version", identity.version);

    auto toolsCap = std::make_unique<juce::DynamicObject>();
    toolsCap->setProperty ("listChanged", false);

    auto resourcesCap = std::make_unique<juce::DynamicObject>();
    resourcesCap->setProperty ("subscribe",   false);  // No live subscription in v1
    resourcesCap->setProperty ("listChanged", false);  // Static catalog bundled with app

    auto promptsCap = std::make_unique<juce::DynamicObject>();
    promptsCap->setProperty ("listChanged", false);  // Static catalog bundled with app

    auto capabilities = std::make_unique<juce::DynamicObject>();
    capabilities->setProperty ("tools",     juce::var (toolsCap.release()));
    capabilities->setProperty ("resources", juce::var (resourcesCap.release()));
    capabilities->setProperty ("prompts",   juce::var (promptsCap.release()));

    auto result = std::make_unique<juce::DynamicObject>();
    result->setProperty ("protocolVersion", negotiatedVersion);
    result->setProperty ("capabilities",    juce::var (capabilities.release()));
    result->setProperty ("serverInfo",      juce::var (serverInfo.release()));

    // Welcome / quick-start. MCP clients surface this string to the model
    // as system context on connect, so an AI lands oriented instead of
    // having to discover the surface from scratch. App-provided (ASCII
    // only) — WFS-DIY's text lives in MCPServer's ServerIdentity setup.
    result->setProperty ("instructions", identity.instructions);

    initialized = true;
    return makeJsonRpcResult (id, juce::var (result.release()));
}

juce::String MCPDispatcher::handleInitialized()
{
    // Notification — no response body, JSON-RPC says return nothing. The
    // transport already sent 200 OK; an empty string here means we just
    // close out. (Streamable HTTP allows an empty body on notifications.)
    return juce::String();
}

//==============================================================================
// tools/list
//==============================================================================

juce::String MCPDispatcher::handleToolsList (const juce::var& id)
{
    // Only advertise descriptors marked listable. The app hides its
    // bulk auto-generated per-parameter tools this way: they stay fully
    // callable by name via tools/call, but keeping them out of the
    // catalog is what took this response from ~240KB to ~34KB (measured
    // in WFS-DIY: 416 registered, 35 listed). Anything hidden is still
    // discoverable — the app's parameter registry reports the owning tool
    // name for every parameter.
    std::vector<ToolDescriptor> descriptors = registry.all();  // copy: we sort and filter it
    const int totalRegistered = static_cast<int> (descriptors.size());

    descriptors.erase (std::remove_if (descriptors.begin(), descriptors.end(),
                                       [] (const ToolDescriptor& d) { return ! d.listable; }),
                       descriptors.end());
    const int hiddenCount = totalRegistered - static_cast<int> (descriptors.size());

    // Order by (tier DESC, name ASC). Several MCP clients truncate
    // tools/list before surfacing it to the model, so putting the
    // destructive tier-3 operations first keeps them visible even under
    // aggressive truncation. Within each tier, alphabetical for stable
    // ordering across calls — which also helps client-side prompt caching.
    std::sort (descriptors.begin(), descriptors.end(),
               [] (const ToolDescriptor& a, const ToolDescriptor& b)
               {
                   if (a.tier != b.tier) return a.tier > b.tier;
                   return a.name.compare (b.name) < 0;
               });

    juce::Array<juce::var> tools;
    for (const auto& descriptor : descriptors)
    {
        auto entry = std::make_unique<juce::DynamicObject>();
        entry->setProperty ("name",        descriptor.name);
        entry->setProperty ("description", descriptor.description);
        entry->setProperty ("inputSchema", descriptor.inputSchema);

        // Phase 6: surface the tier on the tool entry so AI clients can
        // anticipate confirmation requirements without making a speculative
        // call. MCP spec allows custom fields under `_meta`.
        auto meta = std::make_unique<juce::DynamicObject>();
        meta->setProperty ("tier", descriptor.tier);
        entry->setProperty ("_meta", juce::var (meta.release()));

        tools.add (juce::var (entry.release()));
    }

    auto result = std::make_unique<juce::DynamicObject>();
    result->setProperty ("tools", juce::var (tools));

    // Also expose live operator-state on the result so clients see whether
    // the AI is enabled and whether the critical-actions gate is open.
    auto serverState = std::make_unique<juce::DynamicObject>();
    serverState->setProperty ("ai_enabled",           tierEnforcement.isAIEnabled());
    serverState->setProperty ("critical_actions_allowed", tierEnforcement.isSafetyGateOpen());
    // Tell clients that a callable-but-unlisted surface exists, so an AI
    // that reads _meta knows the catalog is curated rather than complete.
    serverState->setProperty ("hidden_tool_count", hiddenCount);
    result->setProperty ("_meta", juce::var (serverState.release()));

    return makeJsonRpcResult (id, juce::var (result.release()));
}

//==============================================================================
// tools/call
//==============================================================================

juce::String MCPDispatcher::handleToolsCall (const juce::var& id, const juce::var& params)
{
    auto* paramsObj = asObject (params);
    if (paramsObj == nullptr)
        return makeJsonRpcError (id, kInvalidParams, "tools/call requires params object");

    juce::String name = paramsObj->getProperty ("name").toString();
    if (name.isEmpty())
        return makeJsonRpcError (id, kInvalidParams, "tools/call requires 'name'");

    juce::var args = paramsObj->getProperty ("arguments");
    if (! args.isObject())
    {
        // Default to empty object if caller omitted arguments.
        args = juce::var (new juce::DynamicObject());
    }

    const ToolDescriptor* tool = registry.find (name);
    if (tool == nullptr)
        return makeJsonRpcError (id, kMethodNotFound, "Tool not found: " + name);

    // Phase 6: tier enforcement. Tier 1 → execute. Tier 2 → require
    // confirmation token (issue one on first call, accept it on second).
    // Tier 3 → also require the operator-controlled gate that allows
    // critical AI actions. Master AI toggle: if disabled, all calls
    // refuse with AIDisabled.
    const int tierOfCall = tool->tierForArgs ? juce::jmax (tool->tier, tool->tierForArgs (args)) : tool->tier;
    const auto tierOutcome = tierEnforcement.evaluate (name, tierOfCall, args);

    auto buildTierResponse = [this, &id, &tierOutcome, &name] (bool isError)
    {
        auto contentItem = std::make_unique<juce::DynamicObject>();
        contentItem->setProperty ("type", "text");
        contentItem->setProperty ("text", tierOutcome.message);

        juce::Array<juce::var> content;
        content.add (juce::var (contentItem.release()));

        auto callResult = std::make_unique<juce::DynamicObject>();
        callResult->setProperty ("content", juce::var (content));
        callResult->setProperty ("isError", isError);

        // Structured payload alongside the human message so AI clients
        // that look at machine-readable fields can react cleanly.
        auto enforcement = std::make_unique<juce::DynamicObject>();
        enforcement->setProperty ("tool",            name);
        enforcement->setProperty ("declared_tier",   tierOutcome.effectiveTier);
        if (tierOutcome.decision == MCPTierEnforcement::Decision::AIDisabled)
        {
            enforcement->setProperty ("ai_disabled", true);
        }
        else if (tierOutcome.confirmationToken.isNotEmpty())
        {
            enforcement->setProperty ("awaiting_confirmation", true);
            enforcement->setProperty ("confirmation_token",    tierOutcome.confirmationToken);
            enforcement->setProperty ("expires_in_seconds",    tierOutcome.secondsUntilExpiry);
            if (tierOutcome.tokenExpiredRecovery)
                enforcement->setProperty ("token_expired_recovery", true);
        }
        else
        {
            enforcement->setProperty ("safety_gate_closed", true);
        }
        callResult->setProperty ("tier_enforcement", juce::var (enforcement.release()));

        const auto notifs = undoEngine.drainPendingNotifications();
        if (! notifs.isEmpty())
            callResult->setProperty ("notifications", juce::var (notifs));

        return makeJsonRpcResult (id, juce::var (callResult.release()));
    };

    if (tierOutcome.decision == MCPTierEnforcement::Decision::AwaitConfirmation)
        return buildTierResponse (false);
    if (tierOutcome.decision == MCPTierEnforcement::Decision::SafetyGateClosed
        || tierOutcome.decision == MCPTierEnforcement::Decision::AIDisabled)
        return buildTierResponse (true);

    // Set up change record envelope for state-modifying tools. Read-only
    // tools pass nullptr to the handler.
    ChangeRecord record;
    record.timestamp = juce::Time::getCurrentTime();
    record.toolName  = name;
    record.arguments = args;

    ChangeRecord* recordPtr = tool->modifiesState ? &record : nullptr;

    ToolResult result;
    if (! runOnMessageThread (*tool, args, recordPtr, result))
    {
        return makeJsonRpcError (id, kInternalError,
                                 "Tool execution timed out: " + name);
    }

    // A call that found nothing to change says so in its result. Filed, it would
    // be an entry with no description and nothing to undo.
    const bool wroteNothing = record.operatorDescription.isEmpty() && record.subWrites.empty()
                              && record.beforeState.isVoid() && record.afterState.isVoid();

    if (recordPtr != nullptr && result.success && ! wroteNothing)
    {
        // Undo steps over a record it has no value to put back from
        if (record.subWrites.empty() && ! record.beforeState.isObject())
            record.undoable = false;

        ringBuffer.push (record);

        // Standard undo/redo: a fresh state-modifying tool call invalidates
        // any pending redo history. Records flagged non-undoable are the
        // exception — they exist to leave an audit trail for actions that
        // can't be reverted (a disk write, say), so they must not discard
        // redo history the operator can still legitimately use.
        if (record.undoable)
            undoEngine.onNewStateModifyingRecord();
    }

    if (! result.success)
    {
        // Map handler-level error to a tools/call result with isError=true.
        auto contentItem = std::make_unique<juce::DynamicObject>();
        contentItem->setProperty ("type", "text");
        contentItem->setProperty ("text",
            "Tool error [" + result.errorCode + "]: " + result.errorMessage);

        juce::Array<juce::var> content;
        content.add (juce::var (contentItem.release()));

        auto callResult = std::make_unique<juce::DynamicObject>();
        callResult->setProperty ("content", juce::var (content));
        callResult->setProperty ("isError", true);

        // Phase 5b Block 3: drain pending cross-actor notifications onto
        // the response envelope. Errors get them too — the AI may need to
        // see the override even when its own tool failed.
        const auto notifs = undoEngine.drainPendingNotifications();
        if (! notifs.isEmpty())
            callResult->setProperty ("notifications", juce::var (notifs));

        return makeJsonRpcResult (id, juce::var (callResult.release()));
    }

    // Wrap the tool's value in MCP's content envelope. Compact JSON keeps
    // the AI-facing surface easy to scan.
    auto contentItem = std::make_unique<juce::DynamicObject>();
    contentItem->setProperty ("type", "text");
    contentItem->setProperty ("text", toCompactJson (result.value));

    juce::Array<juce::var> content;
    content.add (juce::var (contentItem.release()));

    auto callResult = std::make_unique<juce::DynamicObject>();
    callResult->setProperty ("content", juce::var (content));
    callResult->setProperty ("isError", false);

    // Phase 5b Block 3: cross-actor notifications side-channel.
    const auto notifs = undoEngine.drainPendingNotifications();
    if (! notifs.isEmpty())
        callResult->setProperty ("notifications", juce::var (notifs));

    return makeJsonRpcResult (id, juce::var (callResult.release()));
}

//==============================================================================
// resources/list
//==============================================================================

juce::String MCPDispatcher::handleResourcesList (const juce::var& id)
{
    juce::Array<juce::var> arr;
    for (const auto& entry : resources.all())
    {
        auto item = std::make_unique<juce::DynamicObject>();
        item->setProperty ("uri",         entry.uri);
        item->setProperty ("name",        entry.name);
        item->setProperty ("description", entry.description);
        item->setProperty ("mimeType",    entry.mimeType);
        arr.add (juce::var (item.release()));
    }

    auto result = std::make_unique<juce::DynamicObject>();
    result->setProperty ("resources", juce::var (arr));
    return makeJsonRpcResult (id, juce::var (result.release()));
}

//==============================================================================
// resources/read
//==============================================================================

juce::String MCPDispatcher::handleResourcesRead (const juce::var& id, const juce::var& params)
{
    auto* paramsObj = asObject (params);
    if (paramsObj == nullptr)
        return makeJsonRpcError (id, kInvalidParams, "resources/read requires params object");

    const juce::String uri = paramsObj->getProperty ("uri").toString();
    if (uri.isEmpty())
        return makeJsonRpcError (id, kInvalidParams, "resources/read requires 'uri'");

    const ResourceEntry* entry = resources.findByURI (uri);
    if (entry == nullptr)
        return makeJsonRpcError (id, kInvalidParams, "Unknown resource URI: " + uri);

    // An app may hold a resource's body in memory (MCPResourceRegistry's
    // app-supplied catalog); only one with no text is read from disk.
    if (entry->text.isEmpty() && ! entry->file.existsAsFile())
        return makeJsonRpcError (id, kInternalError,
                                 "Resource file missing on disk: " + entry->file.getFullPathName(),
                                 juce::var (entry->uri));

    const juce::String body = entry->text.isNotEmpty() ? entry->text
                                                       : entry->file.loadFileAsString();

    auto contentItem = std::make_unique<juce::DynamicObject>();
    contentItem->setProperty ("uri",      entry->uri);
    contentItem->setProperty ("mimeType", entry->mimeType);
    contentItem->setProperty ("text",     body);

    juce::Array<juce::var> contents;
    contents.add (juce::var (contentItem.release()));

    auto result = std::make_unique<juce::DynamicObject>();
    result->setProperty ("contents", juce::var (contents));
    return makeJsonRpcResult (id, juce::var (result.release()));
}

//==============================================================================
// prompts/list
//==============================================================================

juce::String MCPDispatcher::handlePromptsList (const juce::var& id)
{
    juce::Array<juce::var> arr;
    for (const auto& entry : prompts.all())
    {
        juce::Array<juce::var> argsArr;
        for (const auto& a : entry.arguments)
        {
            auto argObj = std::make_unique<juce::DynamicObject>();
            argObj->setProperty ("name",        a.name);
            argObj->setProperty ("description", a.description);
            argObj->setProperty ("required",    a.required);
            argsArr.add (juce::var (argObj.release()));
        }

        auto item = std::make_unique<juce::DynamicObject>();
        item->setProperty ("name",        entry.name);
        item->setProperty ("description", entry.description);
        item->setProperty ("arguments",   juce::var (argsArr));
        arr.add (juce::var (item.release()));
    }

    auto result = std::make_unique<juce::DynamicObject>();
    result->setProperty ("prompts", juce::var (arr));
    return makeJsonRpcResult (id, juce::var (result.release()));
}

//==============================================================================
// prompts/get
//==============================================================================

juce::String MCPDispatcher::handlePromptsGet (const juce::var& id, const juce::var& params)
{
    auto* paramsObj = asObject (params);
    if (paramsObj == nullptr)
        return makeJsonRpcError (id, kInvalidParams, "prompts/get requires params object");

    const juce::String name = paramsObj->getProperty ("name").toString();
    if (name.isEmpty())
        return makeJsonRpcError (id, kInvalidParams, "prompts/get requires 'name'");

    const PromptEntry* entry = prompts.findByName (name);
    if (entry == nullptr)
        return makeJsonRpcError (id, kInvalidParams, "Unknown prompt: " + name);

    // Validate required arguments. The MCP spec leaves enforcement to the
    // server; we surface specific arg names so the AI client can ask the
    // operator for the missing piece rather than retry blindly.
    const juce::var argsVar = paramsObj->getProperty ("arguments");
    auto* argsObj = asObject (argsVar);

    juce::StringArray providedArgPairs;  // for the preamble
    for (const auto& a : entry->arguments)
    {
        const bool present = (argsObj != nullptr) && argsObj->hasProperty (a.name);
        if (a.required && ! present)
        {
            return makeJsonRpcError (id, kInvalidParams,
                                     "prompts/get for '" + name + "' missing required arg: " + a.name,
                                     juce::var (a.name));
        }
        if (present)
        {
            const juce::String value = argsObj->getProperty (a.name).toString();
            providedArgPairs.add (a.name + "=\"" + value + "\"");
        }
    }

    // Build a small preamble showing what arguments the client passed in,
    // followed by the static template body. None of the v1 templates use
    // {{placeholder}} interpolation; the AI handles the args contextually
    // based on the descriptions in the template.
    juce::String text;
    if (! providedArgPairs.isEmpty())
        text << "[Invoked with: " << providedArgPairs.joinIntoString (", ") << "]\n\n";
    text << entry->templateBody;

    auto contentItem = std::make_unique<juce::DynamicObject>();
    contentItem->setProperty ("type", "text");
    contentItem->setProperty ("text", text);

    auto message = std::make_unique<juce::DynamicObject>();
    message->setProperty ("role",    "user");
    message->setProperty ("content", juce::var (contentItem.release()));

    juce::Array<juce::var> messages;
    messages.add (juce::var (message.release()));

    auto result = std::make_unique<juce::DynamicObject>();
    result->setProperty ("description", entry->description);
    result->setProperty ("messages", juce::var (messages));
    return makeJsonRpcResult (id, juce::var (result.release()));
}

//==============================================================================
// Message-thread hop
//==============================================================================

bool MCPDispatcher::runOnMessageThread (const ToolDescriptor& tool,
                                        const juce::var& args,
                                        ChangeRecord* record,
                                        ToolResult& outResult)
{
    // SimpleWeb worker thread → JUCE message thread, then block on the
    // result. The lambda captures a shared_ptr to its own payload so
    // that on timeout (this function returns before the message thread
    // drains the queue) the lambda still has valid memory to write
    // into. The worker thread also holds a ref while it waits; both
    // refs drop and the payload destructs once the lambda runs.
    struct Payload
    {
        enum Progress { waiting, started, abandoned };
        std::atomic<int> progress { 0 };
        juce::var args;
        ChangeRecord record;
        bool wantsRecord = false;
        std::function<ToolResult (const juce::var&, ChangeRecord*)> handler;
        ToolResult result;
        juce::WaitableEvent done;
    };

    // The app's handlers are safe on this worker thread: run them here and
    // leave the message thread alone (setHandlerThread).
    if (handlerThread == HandlerThread::callerThread)
    {
        spatcore::control::osc::OriginTagScope originScope { spatcore::control::osc::OriginTag::MCP };
        try
        {
            outResult = tool.handler (args, record);
        }
        catch (const std::exception& e)
        {
            outResult = ToolResult::error ("internal_error", juce::String ("Handler threw: ") + e.what());
        }
        catch (...)
        {
            outResult = ToolResult::error ("internal_error", "Handler threw unknown exception");
        }
        return true;
    }

    auto payload = std::make_shared<Payload>();
    payload->args        = args;
    payload->wantsRecord = (record != nullptr);
    if (payload->wantsRecord)
        payload->record = *record;
    payload->handler     = tool.handler;

    juce::MessageManager::callAsync ([payload]()
    {
        // The caller has been told this did not happen, and may have asked again
        int expected = Payload::waiting;
        if (! payload->progress.compare_exchange_strong (expected, Payload::started))
            return;

        spatcore::control::osc::OriginTagScope originScope { spatcore::control::osc::OriginTag::MCP };
        ChangeRecord* recordPtr = payload->wantsRecord ? &payload->record : nullptr;
        try
        {
            payload->result = payload->handler (payload->args, recordPtr);
        }
        catch (const std::exception& e)
        {
            payload->result = ToolResult::error ("internal_error",
                                                  juce::String ("Handler threw: ") + e.what());
        }
        catch (...)
        {
            payload->result = ToolResult::error ("internal_error", "Handler threw unknown exception");
        }
        payload->done.signal();
    });

    if (! payload->done.wait (toolTimeoutMs))
    {
        int expected = Payload::waiting;
        if (payload->progress.compare_exchange_strong (expected, Payload::abandoned))
            return false;   // it never will run

        // It is running: what it changes needs its record
        if (! payload->done.wait (30000))
            return false;
    }

    outResult = std::move (payload->result);
    if (record != nullptr)
        *record = std::move (payload->record);
    return true;
}

//==============================================================================
// Envelope builders
//==============================================================================

juce::String MCPDispatcher::makeJsonRpcResult (const juce::var& id, const juce::var& result) const
{
    auto envelope = std::make_unique<juce::DynamicObject>();
    envelope->setProperty ("jsonrpc", "2.0");
    envelope->setProperty ("id", id);
    envelope->setProperty ("result", result);
    return juce::JSON::toString (juce::var (envelope.release()), true);
}

juce::String MCPDispatcher::makeJsonRpcError (const juce::var& id,
                                              int code,
                                              const juce::String& message,
                                              const juce::var& data) const
{
    auto envelope = std::make_unique<juce::DynamicObject>();
    envelope->setProperty ("jsonrpc", "2.0");
    envelope->setProperty ("id", id);

    auto error = std::make_unique<juce::DynamicObject>();
    error->setProperty ("code", code);
    error->setProperty ("message", message);
    if (! data.isVoid())
        error->setProperty ("data", data);

    envelope->setProperty ("error", juce::var (error.release()));

    return juce::JSON::toString (juce::var (envelope.release()), true);
}

juce::String MCPDispatcher::toCompactJson (const juce::var& v)
{
    return juce::JSON::toString (v, /*allOnOneLine*/ true);
}

} // namespace spatcore::control::mcp
