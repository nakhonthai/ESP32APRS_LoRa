#pragma once

#include <AX25.h>
#include <string.h>

// Like Dire Wolf's ax25_dedupe_crc, ignore the changing repeater path.
// Match both addresses exactly and keep a compact fingerprint of the info
// field in the history. A zero length marks an unused key (Digi needs >=5).
struct DigiKey
{
    AX25Call src;
    AX25Call dst;
    uint32_t fingerprint;
    uint16_t length;

    static DigiKey from(const AX25Msg &msg)
    {
        if (!msg.len || msg.len > sizeof(msg.info))
            return {};
        uint32_t hash = 2166136261u;
        for (size_t i = 0; i < msg.len; ++i)
            hash = (hash ^ msg.info[i]) * 16777619u;
        return {msg.src, msg.dst, hash, static_cast<uint16_t>(msg.len)};
    }

    bool matches(const DigiKey &other) const
    {
        return length && length == other.length && fingerprint == other.fingerprint &&
               src.ssid == other.src.ssid && dst.ssid == other.dst.ssid &&
               !strncmp(src.call, other.src.call, sizeof(src.call)) &&
               !strncmp(dst.call, other.dst.call, sizeof(dst.call));
    }
};

class DigiHistory
{
    // A bounded RF1-only window, independent of the pending TX queue.
    struct Record {
        DigiKey key;
        uint32_t sentAt;
    };
    static constexpr size_t depth = 16;
    Record records[depth] = {};
    size_t next = 0;
    DigiKey inFlight = {};

public:
    void begin(const DigiKey &key) { inFlight = key; }

    void finish(bool success, uint32_t now)
    {
        if (success && inFlight.length)
        {
            records[next] = {inFlight, now};
            next = (next + 1) % depth;
        }
        inFlight = {};
    }

    bool suppress(const DigiKey &key, uint32_t now) const
    {
        if (inFlight.matches(key))
            return true;
        for (const auto &record : records)
            if (now - record.sentAt < 30000u && record.key.matches(key))
                return true;
        return false;
    }
};
