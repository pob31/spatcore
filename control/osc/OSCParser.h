#pragma once

#include <juce_core/juce_core.h>
#include "NetworkStringUtils.h"

namespace spatcore::control::osc
{

/**
 * OSCParser
 *
 * Simple OSC parser that handles messages and bundles.
 * We need our own parser because juce::OSCInputStream is a private class.
 */
namespace OSCParser
{
    // Align position to 4-byte boundary
    inline int alignTo4(int pos) { return (pos + 3) & ~3; }

    // Deepest bundle nesting accepted, the outermost bundle included. Real
    // clients nest one or two levels; the cap bounds the recursion here, and
    // in any listener that walks the parsed tree, for a packet that nests as
    // deep as its size allows.
    constexpr int maxBundleDepth = 16;

    // The readers below take a position the caller advanced itself. Every
    // bounds test is written as "bytes left" (dataSize - pos), never as
    // pos + n: a size read off the wire can be close to INT_MAX, and the
    // addition would overflow into a check that passes.

    // Read a null-terminated OSC string with 4-byte alignment
    inline juce::String readString(const char* data, int dataSize, int& pos)
    {
        if (pos < 0 || pos >= dataSize)
            return {};

        const char* start = data + pos;
        const char* end = start;

        while ((end - data) < dataSize && *end != '\0')
            ++end;

        juce::String result = safeStringFromBytes(start, static_cast<int>(end - start));
        pos = alignTo4(static_cast<int>(end - data + 1));  // Skip null and align
        return result;
    }

    // Read a 4-byte big-endian int32
    inline int32_t readInt32(const char* data, int dataSize, int& pos)
    {
        if (pos < 0 || dataSize - pos < 4)
            return 0;

        uint32_t value = (static_cast<uint8_t>(data[pos]) << 24) |
                         (static_cast<uint8_t>(data[pos + 1]) << 16) |
                         (static_cast<uint8_t>(data[pos + 2]) << 8) |
                         static_cast<uint8_t>(data[pos + 3]);
        pos += 4;
        return static_cast<int32_t>(value);
    }

    // Read a 4-byte big-endian float
    inline float readFloat32(const char* data, int dataSize, int& pos)
    {
        if (pos < 0 || dataSize - pos < 4)
            return 0.0f;

        uint32_t bits = (static_cast<uint8_t>(data[pos]) << 24) |
                        (static_cast<uint8_t>(data[pos + 1]) << 16) |
                        (static_cast<uint8_t>(data[pos + 2]) << 8) |
                        static_cast<uint8_t>(data[pos + 3]);
        pos += 4;

        float result;
        std::memcpy(&result, &bits, sizeof(float));
        return result;
    }

    // Read a 8-byte big-endian int64 (for timetag)
    inline int64_t readInt64(const char* data, int dataSize, int& pos)
    {
        if (pos < 0 || dataSize - pos < 8)
            return 0;

        uint64_t value = 0;
        for (int i = 0; i < 8; ++i)
            value = (value << 8) | static_cast<uint8_t>(data[pos + i]);
        pos += 8;
        return static_cast<int64_t>(value);
    }

    // Parse a single OSC message
    inline juce::OSCMessage parseMessage(const char* data, int dataSize, int& pos)
    {
        // Read address pattern
        juce::String address = readString(data, dataSize, pos);
        if (address.isEmpty() || !address.startsWith("/"))
            throw juce::OSCFormatError("Invalid OSC address pattern");

        juce::OSCMessage message(address);

        // Read type tag string
        juce::String typeTag = readString(data, dataSize, pos);
        if (typeTag.isEmpty() || !typeTag.startsWith(","))
            return message;  // No arguments

        // Parse arguments based on type tags
        for (int i = 1; i < typeTag.length(); ++i)
        {
            char type = static_cast<char>(typeTag[i]);
            switch (type)
            {
                case 'i':  // int32
                    message.addInt32(readInt32(data, dataSize, pos));
                    break;
                case 'f':  // float32
                    message.addFloat32(readFloat32(data, dataSize, pos));
                    break;
                case 's':  // string
                    message.addString(readString(data, dataSize, pos));
                    break;
                case 'b':  // blob
                {
                    int blobSize = readInt32(data, dataSize, pos);
                    // Reject negative or out-of-range blob sizes. A signed
                    // int32 read from the wire can be negative; without this
                    // check the size_t cast wraps to a huge value and trips
                    // juce::MemoryBlock's non-negative-size assert.
                    if (blobSize < 0
                        || static_cast<size_t>(blobSize) > static_cast<size_t>(dataSize - pos))
                    {
                        throw juce::OSCFormatError("Invalid OSC blob size");
                    }
                    message.addBlob(juce::MemoryBlock(data + pos, static_cast<size_t>(blobSize)));
                    pos = alignTo4(pos + blobSize);
                    break;
                }
                case 'd':  // float64: what Max and many scripts send
                case 'h':  // int64
                {
                    if (dataSize - pos < 8)
                        throw juce::OSCFormatError("OSC argument cut short");
                    const int64_t bits = readInt64(data, dataSize, pos);
                    if (type == 'd')
                    {
                        double value = 0.0;
                        std::memcpy(&value, &bits, sizeof(double));
                        message.addFloat32(static_cast<float>(value));
                    }
                    else if (bits >= INT32_MIN && bits <= INT32_MAX)
                        message.addInt32(static_cast<int32_t>(bits));
                    else
                        message.addFloat32(static_cast<float>(bits));
                    break;
                }
                case 'T':  // True
                    message.addArgument(juce::OSCArgument(true));
                    break;
                case 'F':  // False
                    message.addArgument(juce::OSCArgument(false));
                    break;
                default:
                    // Unknown tags would desync the parser: payload size is
                    // tag-dependent (e.g. 't' carries 8 bytes), and the
                    // OSC spec does not permit silently skipping them.
                    // Bail out instead — caller catches OSCFormatError.
                    throw juce::OSCFormatError("Unknown OSC type tag");
            }
        }

        return message;
    }

    // Parse an OSC bundle. dataSize is where this bundle's bytes end: the
    // whole packet at the top level, the element's own end when nested.
    // depth counts the bundles around this one; the caller starts at 0.
    // With `unread`, a message that does not read is left out and its address
    // added there, and the others are kept; without it, the bundle is refused.
    inline juce::OSCBundle parseBundle(const char* data, int dataSize, int& pos, int depth = 0,
                                       juce::StringArray* unread = nullptr)
    {
        if (depth >= maxBundleDepth)
            throw juce::OSCFormatError("OSC bundles nested too deeply");

        // Skip "#bundle" identifier (should already be confirmed)
        pos += 8;

        // Read timetag (8 bytes)
        readInt64(data, dataSize, pos);  // We don't use the timetag currently

        juce::OSCBundle bundle;

        // Read bundle elements
        while (pos < dataSize)
        {
            // Read element size (4 bytes)
            int elementSize = readInt32(data, dataSize, pos);
            if (elementSize <= 0 || elementSize > dataSize - pos)
                break;

            int elementEnd = pos + elementSize;

            // Each element is parsed against its own end. Parsed against the
            // packet's, a nested bundle would read its later siblings as its
            // own children, and its parent would then parse them again: the
            // work doubles with every sibling bundle.
            if (elementSize >= 8 && std::memcmp(data + pos, "#bundle", 7) == 0)
            {
                // Nested bundle
                auto nestedBundle = parseBundle(data, elementEnd, pos, depth + 1, unread);
                bundle.addElement(nestedBundle);
            }
            else
            {
                // Message
                const int elementStart = pos;
                try
                {
                    auto message = parseMessage(data, elementEnd, pos);
                    bundle.addElement(message);
                }
                catch (const juce::OSCFormatError&)
                {
                    if (unread == nullptr)
                        throw;
                    juce::String address;
                    for (int i = elementStart; i < elementEnd && i - elementStart < 80 && data[i] >= 32 && data[i] < 127; ++i)
                        address << juce::String::charToString(static_cast<juce::juce_wchar>(data[i]));
                    unread->add(address.isNotEmpty() ? address : juce::String("a message"));
                }
            }

            pos = elementEnd;  // Ensure we're at the correct position
        }

        return bundle;
    }

} // namespace OSCParser

} // namespace spatcore::control::osc
