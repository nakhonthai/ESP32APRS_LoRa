#include "aprs_is_session.h"
#include "igate_identity.h"
#include <assert.h>
#include <string>

using Event = AprsIsSession::Event;

static Event feed(AprsIsSession &session, const std::string &bytes, uint32_t now)
{
    Event last = Event::None;
    for (char c : bytes)
        last = session.feed(c, now);
    return last;
}

int main()
{
    AprsIsSession session;
    char station[10] = {};
    char login[128];
    assert(formatIgateCall(station, "W1AW", 0) && !strcmp(station, "W1AW"));
    assert(formatIgateCall(station, "HS5TQA", 15) && !strcmp(station, "HS5TQA-15"));
    assert(!formatIgateCall(station, "W1", 1));
    assert(!formatIgateCall(station, "W1AW", 16));
    assert(!formatIgateCall(station, "ABCDEFG", 10));
    assert(!formatIgateCall(station, "ABCDEF12", 0));

    const uint32_t start = UINT32_MAX - 3000;
    assert(session.canConnect(start));
    session.connected(start, station);
    assert(!session.verified() && !session.receiving());
    assert(!session.login(login, 1234, "test", ""));
    assert(!session.timedOut(start + 9999));
    assert(session.timedOut(start + 10000));
    session.failed(start);
    assert(!session.canConnect(start + 4999));
    assert(session.canConnect(start + 5000));
    session.connected(start + 5000, station);

    assert(feed(session, "# aprsc 2.", start + 5001) == Event::None);
    assert(feed(session, "1.0\r", start + 5002) == Event::None);
    assert(feed(session, "\n", start + 5003) == Event::Login);
    assert(!session.verified() && !session.receiving());
    assert(!session.timedOut(start + 15002));
    assert(session.timedOut(start + 15003));
    assert(session.login(login, 1234, "test", "m/10"));
    assert(!strcmp(login, "user HS5TQA-15 pass 1234 vers ESP32APRS_LoRa Vtest filter m/10\r\n"));
    assert(session.login(login, 1234, "test", ""));
    assert(!strcmp(login, "user HS5TQA-15 pass 1234 vers ESP32APRS_LoRa Vtest\r\n"));
    assert(feed(session, "# server heartbeat\r\n", 3000) == Event::Comment);
    assert(feed(session, "W1AW>APRS:>On air\r\n", 3000) == Event::None);
    assert(feed(session, "# logresp HS5TQA-1 verified, server T2\r\n", 3000) == Event::Comment);
    assert(!session.verified());
    assert(feed(session, "# logresp hs5tqa-15 unver", 3000) == Event::None);
    assert(feed(session, "ified, server T2\r\n", 3001) == Event::ReadOnly);
    assert(!session.verified() && session.receiving());
    assert(feed(session, "W1AW>APRS:>On air\r\n", 3100) == Event::Packet);
    assert(!strcmp(session.data(), "W1AW>APRS:>On air"));
    assert(!session.timedOut(20000));
    assert(feed(session, "partial", 3100) == Event::None);
    session.failed(3200);
    assert(!session.verified() && !session.receiving());
    session.connected(8200, station);
    assert(feed(session, "# aprsc 2.1.0\r\n", 8200) == Event::Login);
    assert(feed(session, "# logresp HS5TQA-15 verified, server T2, filter m/10\r\n", 8201) == Event::Verified);
    assert(session.verified() && session.receiving());
    assert(session.matches("hs5tqa-15") && !session.matches("HS5TQA-9"));
    assert(feed(session, std::string(510, 'A') + "\r\n", 8300) == Event::Packet);
    assert(strlen(session.data()) == 510);
    assert(feed(session, std::string(511, 'A') + "\r\n", 8300) == Event::None);
    assert(feed(session, "W1AW>APRS:>Next packet\r\n", 8300) == Event::Packet);
    assert(!strcmp(session.data(), "W1AW>APRS:>Next packet"));

    uint32_t now = UINT32_MAX - 10;
    for (uint32_t wait : {5000, 10000, 20000, 40000, 60000, 60000})
    {
        session.failed(now);
        assert(!session.verified() && !session.receiving());
        assert(!session.canConnect(now + wait - 1));
        now += wait;
        assert(session.canConnect(now));
    }
    puts("APRS-IS session tests passed");
}
