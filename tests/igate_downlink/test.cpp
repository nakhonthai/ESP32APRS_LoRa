// c++ -std=c++11 -Iinclude tests/igate_downlink/test.cpp -o /tmp/igate_downlink && /tmp/igate_downlink
#include "igate_downlink.h"
#include <cassert>
#include <string>

static std::string downlink(const std::string &source, const char *call = "HS5TQA", unsigned ssid = 10)
{
    char line[300];
    assert(source.size() < sizeof(line));
    memcpy(line, source.c_str(), source.size() + 1);
    const size_t n = formatIgateDownlink(line, source.size(), 255, call, ssid);
    if (!n)
    {
        assert(memcmp(line, source.c_str(), source.size() + 1) == 0);
        return {};
    }
    assert(n == strlen(line));
    return line;
}

int main()
{
    const std::string outer = "HS5TQA-10>APE32L,RFONLY:";
    const std::string inner = "}K1ABC-3>APRS,TCPIP,HS5TQA-10*:";
    const std::string message = ":N0CALL   :Keep  spaces : and ,qAR,TCPXX* in text ";
    const std::string packet = "K1ABC-3>APRS,TCPIP*,qAC,SERVER:" + message;
    assert(downlink(packet) == outer + inner + message);
    assert(downlink(packet + "\r") == outer + inner + message);
    assert(downlink(packet + "\r\n") == outer + inner + message);
    assert(downlink("K1ABC-3>APRS,WIDE2-1*,RELAY,I,qAR,N1TEST-1:" + message) == outer + inner + message);
    assert(downlink("K1ABC-3>APRS,WIDE2-1*,RELAY1,RELAY2,RELAY3,RELAY4,qAR,N1TEST-1:" + message) ==
           outer + inner + message);
    assert(downlink("K1ABC-3>APRS:>\x85\x90") == outer + inner + ">\x85\x90");
    assert(downlink("K1ABC>APRS-1:>ready", "hs5tqa", 0) ==
           "HS5TQA>APE32L,RFONLY:}K1ABC>APRS-1,TCPIP,HS5TQA*:>ready");
    assert(downlink("K1ABC>APRS::N0CALL   :?APRSP").size() != 0);
    assert(downlink("K1ABC>APRS,TCPXX*:>ready").empty());
    assert(downlink("K1ABC>APRS,WIDE1-1,RFONLY,qAR,N1TEST:>ready").empty());
    assert(downlink("K1ABC>APRS,NOGATE*:>ready").empty());
    assert(downlink("K1ABC>APRS,qAX,SERVER:>ready").empty());
    assert(downlink("K1ABC>APRS,qAZ,SERVER:>ready").empty());
    assert(downlink("K1ABC>APRS:?IGATE?").empty());
    assert(downlink("K1ABC>APRS:}N1TEST>APRS,TCPIP,K1ABC*:>ready").empty());
    assert(downlink("K1ABC>APRS:>one\rtwo").empty());
    assert(downlink("K1ABC>APRS:>one\ntwo").empty());
    assert(downlink(packet + '\0' + "tail").empty());
    assert(downlink(packet, "LONGCALL", 0).empty());
    assert(downlink(packet, "HS5TQA", 16).empty());

    // AX.25 stores its information as a NUL-terminated string.
    const std::string payload(254 - inner.size(), 'A');
    const std::string source = "K1ABC-3>APRS:" + payload;
    assert(downlink(source) == outer + inner + payload);
    assert(downlink(source + "A").empty());
    char small[] = "K1ABC>APRS:>ready";
    assert(!formatIgateDownlink(small, strlen(small), 255, "HS5TQA", 10));
    assert(!strcmp(small, "K1ABC>APRS:>ready"));
}
