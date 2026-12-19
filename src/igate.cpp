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

extern Configuration config;

static bool gatePathAllowed(const AX25Msg &packet)
{
    for (int i = 0; i < packet.rpt_count; ++i)
    {
        const char *call = packet.rpt_list[i].call;
        if (!strncmp(call, "RFONLY", 6) || !strncmp(call, "TCPIP", 5) ||
            !strncmp(call, "qA", 2) || !strncmp(call, "NOGATE", 6))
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

static bool appendAddress(String &line, const char *call, uint8_t ssid)
{
    return line.concat(call) && (!ssid || (line.concat('-') && line.concat(ssid)));
}

// taskAPRS owns the counters for both filter rejections and enqueue results.
int igateProcess(AX25Msg &packet)
{
    if (packet.len < 2 || packet.len > sizeof(packet.info) ||
        packet.rpt_count > AX25_MAX_RPT || !gatePathAllowed(packet))
        return 0;

    // Reserve one complete TNC2 line, leaving space for the queue's terminator.
    constexpr size_t maxLine = sizeof(txQueueType::Info) - 1;
    String line;
    if (!line.reserve(maxLine) ||
        !appendAddress(line, packet.src.call, packet.src.ssid) ||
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

    const bool useObject = strlen(config.igate_object) >= 3;
    if (!line.concat(",qAR,") ||
        !appendAddress(line, useObject ? config.igate_object : config.igate_mycall,
                       useObject ? 0 : config.igate_ssid) ||
        !line.concat(':'))
        return 0;

    // Copy payload runs without CR/LF. The network writer supplies the line ending.
    size_t start = 0;
    for (size_t i = 0; i <= packet.len; ++i)
    {
        if (i < packet.len && packet.info[i] != '\r' && packet.info[i] != '\n')
            continue;

        const size_t count = i - start;
        if (line.length() + count > maxLine ||
            (count && !line.concat(reinterpret_cast<const char *>(packet.info + start), count)))
            return 0;
        start = i + 1;
    }

    if (!pkgTxPush(line.c_str(), line.length(), 0, INET_CHANNEL))
        return 0;
    log_d("RF2INET: %s", line.c_str());
    return 1;
}
