#ifndef IGATE_IDENTITY_H
#define IGATE_IDENTITY_H

#include <stddef.h>
#include <string.h>

// Use the same station identity for the APRS-IS login and q construct.
// The firmware stores the base call and numeric RF SSID separately.
// https://www.aprs-is.net/Connecting.aspx (Login Format Rules)
inline bool formatIgateCall(char (&out)[10], const char *call, unsigned ssid)
{
    if (!call || ssid > 15)
        return false;

    const size_t suffix = ssid == 0 ? 0 : (ssid < 10 ? 2 : 3);
    size_t n = 0;
    while (n < sizeof(out) && call[n])
    {
        const char c = call[n];
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')))
            return false;
        ++n;
    }
    if (n < 3 || n + suffix >= sizeof(out))
        return false;

    // Eight hex digits identify a server-generated IP in the q construct.
    // https://www.aprs-is.net/q.aspx
    if (!ssid && n == 8 && strspn(call, "0123456789ABCDEFabcdef") == n)
        return false;

    memcpy(out, call, n);
    if (ssid)
    {
        out[n++] = '-';
        if (ssid >= 10)
            out[n++] = '1';
        out[n++] = '0' + ssid % 10;
    }
    out[n] = '\0';
    return true;
}

#endif
