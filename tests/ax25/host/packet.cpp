// Host integration test for the digipeater's AX25Msg -> TNC2 -> HDLC path.
#include <cassert>
#include <cstdio>
#include <cstring>
#include "WString.h"
#include "AX25.h"
#include "stdlib_noniso.h"

// WString uses the ESP32 decimal conversion helper for SSIDs.
extern "C" char *utoa(unsigned int value, char *out, int base)
{
    assert(base == 10);
    sprintf(out, "%u", value);
    return out;
}

#include "packet.inc"

int main()
{
    AX25Msg msg{};
    strcpy(msg.src.call, "W1AW");
    strcpy(msg.dst.call, "APRS");
    strcpy(msg.rpt_list[0].call, "HS0ABC");
    strcpy(msg.rpt_list[1].call, "WIDE2");
    msg.rpt_list[1].ssid = 1;
    msg.rpt_count = 2;
    msg.rpt_flags = 1;
    memcpy(msg.info, ">On air", 7);
    msg.len = 7;

    String text;
    const char expected[] = "W1AW>APRS,HS0ABC*,WIDE2-1:>On air";
    const int len = packet2Raw(text, msg);
    assert(len == sizeof(expected) - 1 && text.length() == strlen(text.c_str()));
    assert(strcmp(text.c_str(), expected) == 0);

    uint8_t encoded[255], body[AX25_MAX_FRAME_LEN];
    const size_t n = ax25_encode_tnc2(encoded, sizeof(encoded), text.c_str(), len);
    assert(n == 42);
    size_t size = 0;
    hdlcDecodeAX25(body, size, encoded, n);
    assert(size == 39 && body[20] == 0xe0 && body[27] == 0x63);
    assert(memcmp(body + 30, msg.info, msg.len) == 0);
    puts("AX.25 packet conversion passed");
}
