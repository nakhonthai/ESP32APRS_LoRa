#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include "WString.h"
#include "config.h"

static Configuration config;
static char strTime[20];
static unsigned checked;

#ifndef ESP_PLATFORM
// Arduino's decimal helper is used by the indexed WiFi command prefixes.
extern "C" char *itoa(int value, char *out, int base)
{
    assert(base == 10);
    sprintf(out, "%d", value);
    return out;
}
#endif

template<size_t N, class Apply>
void check(const char *prefix, char (&target)[N], Apply apply)
{
    const auto verify = [&](const std::string &value) {
        memset(target, 'X', N);
        const std::string line = std::string(prefix) + "\"" + value + "\"";
        apply(String(line.c_str()));
        const std::string expected = value.substr(0, N - 1);
        if (target[expected.size()] != 0 || memcmp(target, expected.data(), expected.size()))
        {
            printf("FAIL %s input=%u capacity=%u\n", prefix, unsigned(value.size()), unsigned(N));
            fflush(stdout);
            assert(false);
        }
        if (N == 3)
        {
            // The radio and display use both symbol bytes by index.
            for (size_t i = expected.size(); i < N; ++i)
                assert(target[i] == 0);
        }
        ++checked;
    };
    verify("");
    verify(std::string(N - 1, 'A'));
    verify(std::string(N, 'B'));
    verify("Z");
    if (!strcmp(prefix, "AT+TIME="))
        verify("2026-12-19 14:30:00");
}

int runAtFields()
{
    checked = 0;
#include "fields.inc"
    assert(checked == 249);
    return checked;
}

#ifndef ESP_PLATFORM
int main()
{
    printf("AT field checks passed: %d cases, 62 destinations\n", runAtFields());
}
#endif
