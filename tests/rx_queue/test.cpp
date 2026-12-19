#include <cassert>
#include <cstring>
#include <cstdio>
#include <deque>
#include <string>
#include "AX25.h"
#include "packet.inc"

unsigned masked;
static bool afskSync = true;
static uint8_t rfch = 1;
static float rssi = -85.5f, snr = 5.5f, freqErr = -120;
static struct { unsigned rxCount, dropCount, allCount; } status;
static std::deque<rxPkgType> records;
static auto *rxQueue = &records;
constexpr int pdPASS = 1;
static int xQueueSend(std::deque<rxPkgType> *q, const rxPkgType *pkg, int wait)
{
    assert(!masked && !wait);
    if (q->size() == 5) return 0;
    q->push_back(*pkg);
    return pdPASS;
}
#include "callback.inc"

static void receive(const std::string &payload)
{
    static const uint8_t header[] = {
        0x82, 0xa0, 0xa4, 0xa6, 0x40, 0x40, 0x60,
        0x90, 0xa6, 0x6a, 0xa8, 0xa2, 0x82, 0x63, 0x03, 0xf0
    };
    AX25Ctx ctx{};
    ax25_init(&ctx, aprs_msg_callback);
    memcpy(ctx.buf, header, sizeof(header));
    memcpy(ctx.buf + sizeof(header), payload.data(), payload.size());
    ctx.frame_len = sizeof(header) + payload.size() + 2;
    ax25_decode(&ctx);
}

static void check(const std::string &expected, unsigned channel = 1)
{
    assert(!records.empty());
    auto entry = records.front();
    records.pop_front();
    assert(entry.rf.rfch == channel);
    AX25Msg out{};
    prepareRxMessage(out, entry);
    assert(out.len == expected.size());
    assert(!memcmp(out.info, expected.data(), out.len) && out.info[out.len] == 0);
}

int main()
{
    rxQueue = nullptr;
    receive(">No queue");
    assert(status.dropCount == 1 && records.empty());
    rxQueue = &records;
    receive(">Signal ?RSSI ?SNR ?FREQ");
    rfch = 2;
    rssi = -61.0f;
    receive(">New ?RSSI");
    rfch = 1;
    afskSync = false;
    receive(">Ignore ?RSSI");
    afskSync = true;
    receive("?RSSI");
    receive(">Last");
    receive(">Full");
    assert(status.allCount == 7 && status.dropCount == 2 && status.rxCount == 5);
    check(">Signal   [RSSI:-85.5dBm] [SNR:5.5dBm] [FREQERR:-120Hz]");
    check(">New [RSSI:-61.0dBm]", 2);
    check(">Ignore ?RSSI");
    check("?RSSI");
    check(">Last");
    const std::string binary(">A\0?RSSI", 8);
    receive(binary);
    check(binary);
    const std::string field = "[RSSI:-61.0dBm]";
    for (size_t n = 1; n <= 250; ++n)
    {
        const std::string prefix(n, 'A');
        const std::string original = prefix + "?RSSI";
        receive(original);
        check(n + field.size() <= 255 ? prefix + field : original);
    }
    const std::string fallback = std::string(230, 'B') + "?RSSI?FREQ";
    receive(fallback);
    check(fallback);
    for (int i = 0; i < 1000; ++i)
    {
        auto text = ">Status " + std::to_string(i);
        receive(text);
        check(text);
    }
    assert(records.empty() && !masked && status.dropCount == 2);
    puts("RX callback passed: mask, queue, RF metadata, 250 field lengths, 1000 round trips");
}
