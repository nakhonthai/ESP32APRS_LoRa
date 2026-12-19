// Run from the project root:
// c++ -std=c++11 -Wall -Wextra -Werror -Itests/igate_rf -Iinclude -Ilib/LibAPRS_LoRa src/igate.cpp tests/igate_rf/test.cpp -o /tmp/test-igate-rf && /tmp/test-igate-rf
#include "igate.h"
#include "igate_identity.h"
#include <cassert>

Configuration config;
bool allocationOK = true;
static bool queueOK = true;
static int checks = 0;
static std::string queued;

bool pkgTxPush(const char *data, size_t size, int delay, uint8_t channel)
{
    assert(delay == 0 && channel == INET_CHANNEL);
    assert(size < sizeof(txQueueType::Info) && data[size] == 0);
    assert(queued.empty());
    if (queueOK)
        queued.assign(data, size);
    return queueOK;
}

static void check(AX25Msg &packet, const std::string &info, const std::string &expected = "")
{
    queued.clear();
    assert(info.size() <= sizeof(packet.info));
    memcpy(packet.info, info.data(), info.size());
    packet.len = info.size();
    const bool accepted = igateProcess(packet);
    if (accepted != !expected.empty() || queued != expected)
    {
        fprintf(stderr, "Case %d expected [%s], got [%s]\n", checks + 1, expected.c_str(), queued.c_str());
        abort();
    }
    ++checks;
}

int main()
{
    AX25Msg p = {};
    p.src = {"HS1ABC", 1};
    p.dst = {"APRS", 0};
    p.ctrl = AX25_CTRL_UI;
    p.pid = AX25_PID_NOLAYER3;
    const std::string rx = "HS1ABC-1>APRS,qAO,HS5TQA-12:";
    const std::string tx = "HS1ABC-1>APRS,qAR,HS5TQA-12:";

    check(p, "?APRS?");
    check(p, ":HS1XYZ   :?APRSP", rx + ":HS1XYZ   :?APRSP");
    check(p, ">TCPIP*,TCPXX,NOGATE:  ", rx + ">TCPIP*,TCPXX,NOGATE:  ");
    check(p, ">hello\r\n", rx + ">hello");
    check(p, ">A\rB");
    check(p, ">A\nB");
    check(p, std::string(">A\0B", 4));
    check(p, ">\x85\x90", rx + ">\x85\x90");
    check(p, std::string(255, 'x'), rx + std::string(255, 'x'));
    p.ctrl = 0;
    check(p, ">hello");
    p.ctrl = AX25_CTRL_UI;
    p.pid = 0;
    check(p, ">hello");
    p.pid = AX25_PID_NOLAYER3;

    config.inet2rf = true;
    for (uint8_t mode : {RF_MODE_LoRa, RF_MODE_G3RUH, RF_MODE_GFSK})
    {
        config.rf_mode = mode;
        check(p, ">hello", tx + ">hello");
    }
    for (uint8_t mode : {RF_MODE_OFF, RF_MODE_AIS})
    {
        config.rf_mode = mode;
        check(p, ">hello", rx + ">hello");
    }
    config.rf_mode = RF_MODE_LoRa;
    config.rf_en = false;
    check(p, ">hello", rx + ">hello");
    config.rf_en = true;
    config.inet2rfFilter = 0;
    check(p, ">hello", rx + ">hello");
    config.inet2rfFilter = FILTER_MESSAGE;

    // Inspect every path hop and every third-party layer, never payload text.
    for (const char *marker : {"RFONLY", "NOGATE", "TCPIP", "TCPXX", "qAR", "qAO", "qAC", "I"})
    {
        p.rpt_count = 1;
        strcpy(p.rpt_list[0].call, marker);
        p.rpt_flags = 1;
        check(p, ">hello");
        check(p, "}ORIGIN>APRS:>hello");
        p.rpt_count = 0;
        check(p, std::string("}ORIGIN>APRS,WIDE1-1,") + marker + "*,GATE:>hello");
        check(p, std::string("}RELAYS>APRS:}ORIGIN>APRS,") + marker + ":>hello");
    }
    check(p, "}ORIGIN>APRS:?IGATE?");
    check(p, "}ORIGIN>TCPXX:>hello");
    check(p, "}TCPIP>APRS:>hello");
    p.dst = {"TCPIP", 0};
    check(p, ">hello");
    p.dst = {"APRS", 0};
    check(p, "}ORIGIN>APRS,TcpIp*:>hello");
    check(p, "}ORIGIN>APRS,TCPXX-1*:>hello");
    check(p, "}NOHEADER");
    check(p, "}ORIGIN>:>hello");
    check(p, "}ORIGIN>APRS:>TCPXX,APRS:  ", "ORIGIN>APRS,qAO,HS5TQA-12:>TCPXX,APRS:  ");
    check(p, "}RELAYS>APRS:}ORIGIN-2>APRS,WIDE1-1*:>hello",
          "ORIGIN-2>APRS,WIDE1-1*,qAO,HS5TQA-12:>hello");

    p.rpt_count = 2;
    p.rpt_list[0] = {"WIDE1", 1};
    for (const char *sat : {"RS0ISS", "YBOX", "YBSAT", "PSAT", "W3ADO", "BJ1SI"})
    {
        strcpy(p.rpt_list[1].call, sat);
        p.rpt_list[1].ssid = 2;
        p.rpt_flags = 1;
        check(p, ">hello");
        p.rpt_flags = 3;
        check(p, ">hello", std::string("HS1ABC-1>APRS,WIDE1-1*,") + sat + "-2*,qAR,HS5TQA-12:>hello");
    }

    p.rpt_count = 8;
    p.rpt_flags = 255;
    std::string header = "HS1ABC-1>APRS";
    for (auto &hop : p.rpt_list)
    {
        hop = {"WIDE1", 1};
        header += ",WIDE1-1*";
    }
    header += ",qAR,HS5TQA-12:";
    std::string body(sizeof(txQueueType::Info) - 1 - header.size(), 'X');
    check(p, body, header + body);
    check(p, body + 'X');
    p.rpt_count = 0;
    allocationOK = false;
    check(p, ">hello");
    allocationOK = true;
    queueOK = false;
    check(p, ">hello");
    queueOK = true;

    config.igate_ssid = 0;
    check(p, ">hello", "HS1ABC-1>APRS,qAR,HS5TQA:>hello");
    strcpy(config.igate_mycall, "HS5TEST");
    check(p, ">hello", "HS1ABC-1>APRS,qAO,HS5TEST:>hello");
    strcpy(config.igate_mycall, "HS5TQA");
    config.igate_ssid = 16;
    check(p, ">hello");
    char call[10];
    assert(formatIgateCall(call, "HS5TQA", 15) && !strcmp(call, "HS5TQA-15"));
    assert(formatIgateCall(call, "HS5TQA", 1) && !strcmp(call, "HS5TQA-1"));
    assert(!formatIgateCall(call, "HS", 0));
    assert(!formatIgateCall(call, "WX SITE", 0));
    assert(!formatIgateCall(call, "HS5TQA-0", 1));
    assert(!formatIgateCall(call, "ABCDEFG", 15));
    assert(!formatIgateCall(call, "A123BCDE", 0));
    assert(formatIgateCall(call, "A123GHIJ", 0));
    printf("Passed %d RF-to-IS cases and station identity checks\n", checks);
}
