#ifndef IGATE_DOWNLINK_H
#define IGATE_DOWNLINK_H

#include "igate_identity.h"
#include <stdio.h>
#include <strings.h>

// https://www.aprs-is.net/IGateDetails.aspx (Gating Criteria and Paths)
// Check complete path tokens only, ignoring a used flag or numeric SSID.
inline bool blockedIgateHop(const char *hop, size_t length)
{
    size_t n = 0;
    while (n < length && hop[n] != '*' && hop[n] != '-')
        ++n;
    // qAX denotes an unverified login. qAZ is a server command (q.aspx).
    return (n == 5 && !strncasecmp(hop, "TCPXX", n)) ||
           (n == 6 && (!strncasecmp(hop, "NOGATE", n) || !strncasecmp(hop, "RFONLY", n))) ||
           (n == 3 && (!memcmp(hop, "qAX", n) || !memcmp(hop, "qAZ", n)));
}

// Rewrite a complete TNC2 line after its last APRS-IS consumer. The caller
// owns the opt-in and packet type policy. Leave rejected lines unchanged.
template <size_t N>
inline size_t formatIgateDownlink(char (&line)[N], size_t length, size_t infoCapacity,
                                  const char *call, unsigned ssid)
{
    char gate[10];
    if (length >= N || line[length] || !formatIgateCall(gate, call, ssid) || strlen(call) > 6)
        return 0;
    for (char *p = gate; *p; ++p)
        if (*p >= 'a' && *p <= 'z')
            *p -= 'a' - 'A';

    if (length && line[length - 1] == '\n')
        --length;
    if (length && line[length - 1] == '\r')
        --length;
    if (strcspn(line, "\r\n") != length)
        return 0;

    const char *colon = strchr(line, ':');
    if (!colon || colon + 1 >= line + length || colon[1] == '?' || colon[1] == '}')
        return 0;

    const char *addressEnd = line + strcspn(line, ",:");
    const char *arrow = strchr(line, '>');
    if (!arrow || arrow == line || arrow + 1 >= addressEnd ||
        arrow - line > 9 || addressEnd - (arrow + 1) > 9)
        return 0;
    for (const char *p = addressEnd; p < colon; )
    {
        const char *hop = p + 1;
        const size_t count = strcspn(hop, ",:");
        if (!count || blockedIgateHop(hop, count))
            return 0;
        p = hop + count;
    }

    // Keep the local RF route. Replace the entire Internet path, including
    // q and I constructs, with the mandatory third-party TCPIP path.
    constexpr char route[] = ">APE32L,RFONLY:";
    char prefix[64]; // Two gate IDs, two TNC2 addresses (up to 9 each), and delimiters.
    const int n = snprintf(prefix, sizeof(prefix), "%s%s}%.*s,TCPIP,%s*:",
                           gate, route, (int)(addressEnd - line), line, gate);
    if (n <= 0 || (size_t)n >= sizeof(prefix))
        return 0;

    const size_t payloadLength = (line + length) - (colon + 1);
    const size_t total = n + payloadLength;
    const size_t outerLength = strlen(gate) + sizeof(route) - 1;
    if (total >= N || total - outerLength >= infoCapacity)
        return 0;

    memmove(line + n, colon + 1, payloadLength);
    memcpy(line, prefix, n);
    line[total] = '\0';
    return total;
}

#endif
