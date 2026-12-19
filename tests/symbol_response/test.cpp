// Exercise the real handler and HTML holder with a deferred HTTP response.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>

struct String : std::string {
    using std::string::string;
    int toInt() const { return std::atoi(c_str()); }
};
#define F(x) x
static bool isValidNumber(const String &s) { return s.find_first_of("0123456789") != s.npos; }
static bool failAllocation;
static char *live;
static unsigned releases;
static char *allocateStringMemory(size_t n)
{
    assert(!live);
    return live = failAllocation ? nullptr : static_cast<char *>(calloc(n, 1));
}
static void releasePage(void *p)
{
    assert(p && p == live);
    live = nullptr;
    ++releases;
    free(p);
}
using Fill = std::function<size_t(uint8_t *, size_t, size_t)>;
struct AsyncWebServerResponse {
    size_t length;
    Fill fill;
    unsigned headers = 0;
    void addHeader(const std::string &name, const std::string &value)
    {
        if (name == "Symbol" && value == "content") headers |= 1;
        if (name == "Cache-Control" && value == "no-cache") headers |= 2;
    }
};
struct AsyncWebServerRequest {
    String selector;
    int status = 0;
    std::unique_ptr<AsyncWebServerResponse> response;
    int args() const { return !selector.empty(); }
    String argName(int) const { return "sel"; }
    String arg(int) const { return selector; }
    AsyncWebServerResponse *beginResponse(const String &type, size_t n, Fill f)
    {
        assert(type == "text/html");
        return new AsyncWebServerResponse{n, f};
    }
    AsyncWebServerResponse *beginResponse_P(int, const String &, const uint8_t *, size_t n)
    {
        return new AsyncWebServerResponse{n, {}};
    }
    void send(AsyncWebServerResponse *r) { status = 200; response.reset(r); }
    void send(int code, const char *, const char *) { status = code; }
};
#define free(p) releasePage(p)
#include "symbol.inc"
#undef free

int main()
{
    for (const char *sel : {"", "0", "1", "2", "3"})
    {
        for (bool disconnect : {false, true})
        {
            AsyncWebServerRequest request;
            request.selector = sel;
            unsigned before = releases;
            handle_symbol(&request);
            auto *response = request.response.get();
            assert(live && releases == before);
            assert(request.status == 200 && response && response->headers == 3);
            const std::string expected(live);
            assert(response->length == expected.size());
            const bool tracker = *sel && *sel <= '2';
            assert(expected.size() == (tracker ? 21924u : 21540u));
            const std::string prefix = tracker ? std::string(sel) + "," : "";
            for (int table = 1; table <= 2; ++table)
            {
                for (int i = 33; i <= 128; ++i)
                {
                    const std::string call = "setValue(" + prefix + std::to_string(i) +
                                             "," + std::to_string(table) + ");";
                    assert(expected.find(call) != expected.npos);
                }
            }
            uint8_t chunk[137];
            std::string body;
            while (body.size() < response->length)
            {
                auto n = response->fill(chunk, sizeof(chunk), body.size());
                assert(n && n <= sizeof(chunk));
                body.append(reinterpret_cast<char *>(chunk), n);
                if (disconnect) break;
            }
            assert(live && body == expected.substr(0, body.size()));
            if (!disconnect)
            {
                assert(body == expected);
                assert(!response->fill(chunk, sizeof(chunk), body.size()));
            }
            request.response.reset();
            assert(!live && releases == before + 1);
        }
    }
    failAllocation = true;
    AsyncWebServerRequest request;
    handle_symbol(&request);
    assert(request.status == 503 && !request.response && !live);
    puts("Symbol response passed: 5 selector cases, 192 icons each, completion, disconnect and allocation failure");
}
