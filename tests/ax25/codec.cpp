// Standalone codec regression tests. No radio, SPI or FreeRTOS required.
#include "AX25.h"
#include <stdio.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) { printf("FAIL line %d: %s\n", __LINE__, #expr); return false; } } while (0)

static bool checkFrame(const char *tnc2, size_t expected, const uint8_t *golden = nullptr)
{
    ax25frame frame;
    AX25Ctx ctx{};
    uint8_t encoded[AX25_MAX_FRAME_LEN + 1];
    uint8_t decoded[AX25_MAX_FRAME_LEN];
    size_t decodedLen = 0;

    CHECK(ax25_encode(frame, tnc2, strlen(tnc2)));
    memset(encoded, 0x55, sizeof(encoded));
    CHECK(hdlcFrame(encoded, expected, &ctx, &frame) == expected);
    CHECK(encoded[expected] == 0x55);
    if (golden)
        CHECK(memcmp(encoded, golden, expected) == 0);
    hdlcDecodeAX25(decoded, decodedLen, encoded, expected);
    CHECK(decodedLen > 0 && decodedLen == ctx.frame_len);
    CHECK(memcmp(decoded, ctx.buf, decodedLen) == 0);

    uint8_t tx[255];
    CHECK(ax25_encode_tnc2(tx, sizeof(tx), tnc2, strlen(tnc2)) == expected);
    CHECK(memcmp(encoded, tx, expected) == 0);

    // A valid FCS can precede the final flag. The whole frame must fit.
    encoded[expected - 1] = 0x55;
    CHECK(hdlcFrame(encoded, expected - 1, &ctx, &frame) == 0);
    CHECK(encoded[expected - 1] == 0x55);
    CHECK(ctx.frame_len == 0);
    return true;
}

bool runAx25Tests()
{
    // Captured with the original encoder given sufficient output space.
    static const uint8_t golden[] = {
        0x7e, 0x82, 0xa0, 0xa4, 0xa6, 0x40, 0x40, 0x60, 0xae, 0x62, 0x82, 0xae,
        0x40, 0x40, 0x60, 0xae, 0x62, 0x84, 0x86, 0x40, 0x40, 0x61, 0x03, 0xf0,
        0x3e, 0x9e, 0xdc, 0x40, 0xc2, 0xd2, 0xe4, 0xc0, 0xeb, 0xfd, 0xfc
    };
    const char *rf1 = "W1AW>APRS,W1BC:>On air";
    const char *rf2 = "W1AW>APRS,W1BC,W2BC,W3BC:>On air";
    uint8_t packet[255];
    CHECK(ax25_encode_tnc2(packet, strlen(rf1) + 10, rf1, strlen(rf1)) == 0);
    CHECK(ax25_encode_tnc2(packet, strlen(rf2) + 16, rf2, strlen(rf2)) == 0);
    CHECK(checkFrame(rf1, sizeof(golden), golden));
    CHECK(checkFrame(rf2, 49));
    CHECK(checkFrame("N0CALL-15>APRS:>On air", 28));
    CHECK(checkFrame("HS5TQA-1>APRS,WIDE1-1:>On air", 35));

    // Independent UI frame from pyham-ax25 1.0.3 (legacy C bits), FCS
    // from crccheck 1.3.1 CRC-16/IBM-SDLC, then LSB-first HDLC stuffing.
    // The H bit is in the first repeater SSID octet, after all six letters.
    static const uint8_t repeated[] = {
        0x7e, 0x82, 0xa0, 0xa4, 0xa6, 0x40, 0x40, 0x60, 0xae, 0x62, 0x82, 0xae,
        0x40, 0x40, 0x60, 0x90, 0xa6, 0x60, 0x82, 0x84, 0x86, 0xe0, 0xae, 0x92,
        0x88, 0x8a, 0x64, 0x40, 0x63, 0x03, 0xf0, 0x3e, 0x9e, 0xdc, 0x40, 0xc2,
        0xd2, 0xe4, 0x98, 0x9b, 0xfc, 0xfc
    };
    CHECK(checkFrame("W1AW>APRS,HS0ABC*,WIDE2-1:>On air", sizeof(repeated), repeated));

    char line[300] = "W1AW>APRS:>";
    const size_t prefix = strlen(line);
    memset(line + prefix, 'A', 234);
    line[prefix + 234] = 0;
    CHECK(ax25_encode_tnc2(packet, sizeof(packet), line, strlen(line)) == 0);
    line[prefix + 233] = 0;
    CHECK(ax25_encode_tnc2(packet, sizeof(packet), line, strlen(line)) == 255);
    CHECK(checkFrame(line, 255));
    line[prefix + 227] = 0;
    CHECK(ax25_encode_tnc2(packet, 248, line, strlen(line)) == 0);
    line[prefix + 226] = 0;
    CHECK(ax25_encode_tnc2(packet, 248, line, strlen(line)) == 248);
    line[prefix + 43] = 0;
    CHECK(ax25_encode_tnc2(packet, 64, line, strlen(line)) == 0);
    line[prefix + 42] = 0;
    CHECK(ax25_encode_tnc2(packet, 64, line, strlen(line)) == 64);

    // Local RX needs only the unstuffed body, even when it exceeds the TX limit.
    ax25frame frame;
    AX25Ctx ctx{};
    memset(line + prefix, 'A', AX25_MAX_INFO_LEN);
    line[prefix + AX25_MAX_INFO_LEN] = 0;
    CHECK(ax25_encode(frame, line, strlen(line)));
    CHECK(frame.truncated);
    CHECK(!ax25_build_frame(ctx, frame));
    line[prefix + AX25_MAX_INFO_LEN - 1] = 0;
    CHECK(ax25_encode(frame, line, strlen(line)));
    CHECK(ax25_build_frame(ctx, frame));
    CHECK(ctx.frame_len == AX25_MIN_FRAME_LEN + AX25_MAX_INFO_LEN);
    CHECK(frame.data[AX25_MAX_INFO_LEN] == 0);

    const char *fullPath = "W1AW>APRS,W1BC,W2BC,W3BC,W4BC,W5BC,W6BC,W7BC,W8BC:>On air";
    CHECK(ax25_encode(frame, fullPath, strlen(fullPath)));
    CHECK(ax25_build_frame(ctx, frame));
    CHECK(ctx.buf[69] & 1);
    const char *extraHop = "W1AW>APRS,W1BC,W2BC,W3BC,W4BC,W5BC,W6BC,W7BC,W8BC,W9BC:>On air";
    CHECK(ax25_encode_tnc2(packet, sizeof(packet), extraHop, strlen(extraHop)) == 0);
    return true;
}

#ifndef ESP_PLATFORM
int main()
{
    if (!runAx25Tests())
        return 1;
    puts("AX.25 codec tests passed");
    return 0;
}
#endif
