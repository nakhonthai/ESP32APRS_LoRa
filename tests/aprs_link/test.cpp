#include <atomic>
#include <cassert>
#include <cstdint>
#include <string>
#include <mutex>
#include "aprs_is_session.h"
#include "igate_identity.h"
#define VERSION "1.0"
#define VERSION_BUILD "x"
#define pdMS_TO_TICKS(n) n
using StaticSemaphore_t = std::mutex;
using SemaphoreHandle_t = std::mutex *;
constexpr int pdTRUE = 1, portMAX_DELAY = 1000;
static auto xSemaphoreCreateMutexStatic(StaticSemaphore_t *m) { return m; }
static bool busy;
static int xSemaphoreTake(SemaphoreHandle_t m, int) { return !busy && m->try_lock(); }
static void xSemaphoreGive(SemaphoreHandle_t m) { m->unlock(); }
struct Settings {
    bool igate_en = true;
    char igate_mycall[10] = "HS5TQA";
    char igate_filter[30] = "r/12/101/25";
    int igate_ssid = 10, aprs_port = 14580;
    char igate_host[21] = "mock";
} config;
static uint32_t now;
static uint32_t millis() { return now; }
struct Parse { unsigned passCode(const char *) { return 123; } } aprsParse;
static std::string input, output;
static bool online = false, accept = false, shortWrite = false;
static int attempts;
static size_t budget = SIZE_MAX;
class WiFiClient {
public:
    bool connect(const char *, int, int) { ++attempts; return online = accept; }
    void stop() { online = false; input.clear(); }
    void setNoDelay(bool) {}
    bool connected() { return online; }
    int available() { return input.size(); }
    int read() {
        if (input.empty()) return -1;
        int c = (unsigned char)input[0]; input.erase(0, 1); return c;
    }
    size_t write(const uint8_t *data, size_t len) {
        assert(online);
        if (shortWrite) --len;
        if (len > budget) len = budget;
        budget -= len;
        output.append((const char *)data, len);
        return len;
    }
    size_t write(const char *s) { return write((const uint8_t *)s, strlen(s)); }
};
using TaskHandle_t = int *;
static int deleted;
static void vTaskDelete(TaskHandle_t t) { assert(t); ++deleted; }
#include "link.inc"
// NetworkClient::write returns a byte count. Check every possible count
// across the two calls (payload, CRLF), including a complete write.
static void checkWriteCounts()
{
    using Event = AprsIsSession::Event;
    const std::string login = "user HS5TQA-10 pass 123 vers ESP32APRS_LoRa V1.0x filter r/12/101/25\r\n";
    char raw[300]{};
    shortWrite = false;
    for (size_t n = 0; n < login.size(); ++n)
    {
        AprsIsLink link;
        output.clear();
        budget = n;
        link.poll(raw);
        input = "# aprsc 2.1\r\n";
        link.poll(raw);
        assert(output == login.substr(0, n));
        assert(!online && !link.receiving() && !link.writeLine("next"));
    }
    unsigned cases = 0;
    for (size_t len = 1; len <= 510; ++len)
    {
        const std::string payload(len, 'A');
        const std::string expected = payload + "\r\n";
        for (size_t n = 0; n <= expected.size(); ++n)
        {
            AprsIsLink link;
            budget = login.size();
            output.clear();
            link.poll(raw);
            input = "# aprsc 2.1\r\n";
            link.poll(raw);
            assert(output == login && !link.connected());
            input = "# logresp HS5TQA-10 verified, server T2TEST\r\n";
            assert(link.poll(raw) == Event::Verified);
            budget = n;
            output.clear();
            const bool complete = n == expected.size();
            assert(link.writeLine(payload.c_str(), len) == complete);
            assert(output == expected.substr(0, n));
            assert(link.connected() == complete);
            if (!complete)
            {
                budget = SIZE_MAX;
                assert(!link.writeLine("next") && output == expected.substr(0, n));
                link.poll(raw);
                assert(!online);
            }
            ++cases;
        }
    }
    printf("Exact byte counts passed: %zu incomplete logins, %u payload/CRLF cases\n",
           login.size(), cases);
}

int main()
{
    using Event = AprsIsSession::Event;
    char raw[300]{};
    AprsIsLink link;
    now = UINT32_MAX - 1000;
    link.poll(raw);
    assert(attempts == 1 && !link.connected() && output.empty());
    accept = true;
    now += 4999;
    link.poll(raw);
    assert(attempts == 1);
    ++now;
    link.poll(raw);
    assert(attempts == 2 && !link.connected());
    input = "# aprsc 2.";
    link.poll(raw);
    assert(output.empty());
    input = "1.0\r\n";
    link.poll(raw);
    assert(output == "user HS5TQA-10 pass 123 vers ESP32APRS_LoRa V1.0x filter r/12/101/25\r\n");
    output.clear();
    assert(!link.writeLine("W1AW>APRS:>test"));
    input = "# logresp HS5TQA-10 verified, server T2TEST\r\n";
    assert(link.poll(raw) == Event::Verified && link.connected());
    assert(link.writeLine("line trailing data", 4) && output == "line\r\n");
    input = "W1AW>APRS:>hello\r";
    assert(link.poll(raw) == Event::None);
    input = "\n";
    assert(link.poll(raw) == Event::Packet && !strcmp(raw,"W1AW>APRS:>hello"));
    input = "W1AW>APRS:>" + std::string(300, 'a') + "\r\nW1AW>APRS:>next\r\n";
    assert(link.poll(raw) != Event::Packet);
    assert(link.poll(raw) == Event::Packet && !strcmp(raw, "W1AW>APRS:>next"));
    shortWrite = true;
    output.clear();
    assert(!link.writeLine("line") && !link.connected() && output == "lin");
    link.poll(raw);
    assert(!online);
    now += 5000;
    shortWrite = false;
    link.poll(raw);
    assert(online);
    input = "# aprsc 2.1\r\n";
    link.poll(raw);
    input = "# logresp HS5TQA-10 unverified, server T2TEST\r\n";
    assert(link.poll(raw) == Event::ReadOnly);
    assert(link.receiving() && !link.connected() && !link.writeLine("offline"));
    TaskHandle_t network = &attempts;
    busy = true;
    assert(!link.stopNetworkTask(network) && network && !deleted);
    assert(!link.receiving());
    busy = false;
    assert(link.stopNetworkTask(network) && !network && deleted == 1);
    assert(!online && !link.connected());
    link.poll(raw);
    now += 60000;
    link.poll(raw);
    assert(online);
    shortWrite = true;
    input = "# aprsc 2.1\r\n";
    link.poll(raw);
    assert(!online && !link.connected());
    checkWriteCounts();
    puts("Read-only login, Mode B busy/deferred deletion, wake and short login passed");
    puts("Offline TCP link passed: retry, split banner, login, gate, split RX, long line, short write");
}
