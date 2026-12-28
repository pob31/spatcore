#pragma once

// First in the file that includes it: winsock2.h has to come before windows.h.
#if defined (_WIN32)
 #ifndef NOMINMAX
  #define NOMINMAX
 #endif
 #include <winsock2.h>
 #include <ws2tcpip.h>
#else
 #include <netdb.h>
 #include <sys/socket.h>
#endif

#include <juce_core/juce_core.h>

/*
    The numeric addresses of a computer that is given by name, for the sockets
    JUCE opens: they are bound to IPv4, while its own lookup takes the first
    address there is, which on most Windows computers is an IPv6 one. Everything
    sent there is lost, and nothing says so.
*/
namespace spatcore::control::osc::HostLookup
{
    inline bool isAddress (const juce::String& host)
    {
        return host.containsOnly ("0123456789.") || host.containsChar (':');
    }

    /** The host itself when it is an address already; none when it is not known.
        Waits for the DNS server, which can be long when it does not answer. */
    inline juce::StringArray addressesOf (const juce::String& host)
    {
        if (isAddress (host))
            return { host };

        const juce::DatagramSocket startsWinsock;

        addrinfo hints {};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        addrinfo* found = nullptr;
        juce::StringArray addresses;
        if (getaddrinfo (host.toRawUTF8(), nullptr, &hints, &found) != 0)
            return addresses;

        for (auto* a = found; a != nullptr; a = a->ai_next)
        {
            char text[NI_MAXHOST] {};
            if (getnameinfo (a->ai_addr, (socklen_t) a->ai_addrlen, text, sizeof (text), nullptr, 0, NI_NUMERICHOST) == 0)
                addresses.addIfNotAlreadyThere (text);
        }
        freeaddrinfo (found);
        return addresses;
    }
}
