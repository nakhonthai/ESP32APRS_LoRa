/*
 Name:		ESP32APRS
 Created:	13-10-2023 14:27:23
 Author:	HS5TQA/Atten
 Github:	https://github.com/nakhonthai
 Facebook:	https://www.facebook.com/atten
 Support IS: host:aprs.dprns.com port:14580 or aprs.hs5tqa.ampr.org:14580
 Support IS monitor: http://aprs.dprns.com:14501 or http://aprs.hs5tqa.ampr.org:14501
*/

#include "igate.h"
#include "igate_identity.h"
#include <strings.h>

extern Configuration config;

// Check address tokens only. A payload may legitimately mention these words.
// https://www.aprs-is.net/IGateDetails.aspx
static bool internetMarker(const char *call, size_t len)
{
    return len == 5 && (!strncasecmp(call, "TCPIP", len) || !strncasecmp(call, "TCPXX", len));
}

static bool blockedHop(const char *call, size_t len)
{
    return internetMarker(call, len) ||
           (len == 6 && (!strncasecmp(call, "RFONLY", len) || !strncasecmp(call, "NOGATE", len))) ||
           (len == 3 && !strncasecmp(call, "qA", 2)) ||
           (len == 1 && (call[0] == 'I' || call[0] == 'i'));
}

static bool gatePathAllowed(const AX25Msg &packet)
{
    if (internetMarker(packet.src.call, strlen(packet.src.call)) ||
        internetMarker(packet.dst.call, strlen(packet.dst.call)))
        return false;

    for (int i = 0; i < packet.rpt_count; ++i)
    {
        const char *call = packet.rpt_list[i].call;
        if (blockedHop(call, strlen(call)))
            return false;

        // The AX.25 decoder stores the H bit separately from the callsign.
        // Only the matching satellite hop can satisfy the repeat requirement.
        if (!(packet.rpt_flags & (1u << i)) &&
            (!strncmp(call, "RS0ISS", 6) || !strncmp(call, "YBOX", 4) ||
             !strncmp(call, "YBSAT", 5) || !strncmp(call, "PSAT", 4) ||
             !strncmp(call, "W3ADO", 5) || !strncmp(call, "BJ1SI", 5)))
            return false;
    }
    return true;
}

// A third-party packet carries a TNC2 header, not decoded AX.25 addresses.
// Validate the header in place so the original spelling and path survive.
static bool validInnerAddress(const char *begin, const char *end, bool source, bool hop)
{
    if (hop && end > begin && end[-1] == '*')
        --end;
    if (begin == end || end - begin > 9)
        return false;
    const char *baseEnd = end;
    for (const char *p = begin; p < end; ++p)
    {
        const char c = *p;
        if (c == '-' && baseEnd == end)
        {
            baseEnd = p;
            if (end - p < 2 || end - p > 3 || (end - p == 2 && p[1] == '0'))
                return false;
        }
        else if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')))
            return false;
    }
    const size_t len = baseEnd - begin;
    if (len < (source ? 3u : 1u))
        return false;
    return hop ? !blockedHop(begin, len) : !internetMarker(begin, len);
}

static bool validInnerHeader(const char *begin, const char *end)
{
    const char *sep = static_cast<const char *>(memchr(begin, '>', end - begin));
    if (!sep || !validInnerAddress(begin, sep, true, false))
        return false;

    bool hop = false;
    do
    {
        begin = sep + 1;
        sep = static_cast<const char *>(memchr(begin, ',', end - begin));
        if (!validInnerAddress(begin, sep ? sep : end, false, hop))
            return false;
        hop = true;
    } while (sep);
    return true;
}

static bool appendAddress(String &line, const char *call, uint8_t ssid)
{
    return line.concat(call) && (!ssid || (line.concat('-') && line.concat(ssid)));
}

// taskAPRS owns the counters for both filter rejections and enqueue results.
int igateProcess(AX25Msg &packet)
{
    if (packet.ctrl != AX25_CTRL_UI || packet.pid != AX25_PID_NOLAYER3 ||
        packet.len == 0 || packet.len > sizeof(packet.info) ||
        packet.rpt_count > AX25_MAX_RPT || !gatePathAllowed(packet))
        return 0;

    char station[10];
    if (!formatIgateCall(station, config.igate_mycall, config.igate_ssid))
        return 0;

    // Accept one trailing line ending. Never join payload fragments or change
    // whitespace. The network writer supplies the APRS-IS CRLF terminator.
    const char *data = reinterpret_cast<const char *>(packet.info);
    const char *end = data + packet.len;
    if (end[-1] == '\n')
        --end;
    if (end > data && end[-1] == '\r')
        --end;
    if (memchr(data, '\r', end - data) || memchr(data, '\n', end - data) ||
        memchr(data, '\0', end - data))
        return 0;

    // Check each wrapper before removing it. Never gate generic queries.
    // https://www.aprs-is.net/IGating.aspx
    const char *inner = nullptr;
    while (data < end && *data == '}')
    {
        inner = data + 1;
        const char *colon = static_cast<const char *>(memchr(inner, ':', end - inner));
        if (!colon || !validInnerHeader(inner, colon))
            return 0;
        data = colon + 1;
    }
    if (data == end || *data == '?')
        return 0;

    constexpr size_t maxLine = sizeof(txQueueType::Info) - 1;
    String line;
    if (!line.reserve(maxLine))
        return 0;
    if (inner)
    {
        if (!line.concat(inner, data - inner - 1))
            return 0;
    }
    else
    {
        if (!appendAddress(line, packet.src.call, packet.src.ssid) ||
            !line.concat('>') || !appendAddress(line, packet.dst.call, packet.dst.ssid))
            return 0;
        for (int i = 0; i < packet.rpt_count; ++i)
        {
            const AX25Call &hop = packet.rpt_list[i];
            if (!line.concat(',') || !appendAddress(line, hop.call, hop.ssid))
                return 0;
            if ((packet.rpt_flags & (1u << i)) && !line.concat('*'))
                return 0;
        }
    }

    // INET-to-RF uses the primary radio. An unwrapped third-party origin
    // was not heard directly, so do not advertise a message return route.
    // https://www.aprs-is.net/q.aspx (Client Generated)
    const bool txMode = config.rf_mode == RF_MODE_LoRa || config.rf_mode == RF_MODE_G3RUH ||
                        config.rf_mode == RF_MODE_GFSK;
    const bool canMessage = !inner && config.inet2rf && (config.inet2rfFilter & FILTER_MESSAGE) &&
                            config.rf_en && txMode && strlen(config.igate_mycall) <= 6;
    const size_t payloadLen = end - data;
    if (!line.concat(canMessage ? ",qAR," : ",qAO,") || !line.concat(station) ||
        !line.concat(':') || line.length() + payloadLen > maxLine ||
        !line.concat(data, payloadLen))
        return 0;

    if (!pkgTxPush(line.c_str(), line.length(), 0, INET_CHANNEL))
        return 0;
    log_d("RF2INET: %s", line.c_str());
    return 1;
}
