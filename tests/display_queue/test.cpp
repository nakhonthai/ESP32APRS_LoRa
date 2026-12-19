#include <cassert>
#include <cstring>
#include <cstdio>
#include <string>

struct DisplayPacket;
using QueueHandle_t = DisplayPacket *;
constexpr int pdPASS = 1;
static int xQueueSend(QueueHandle_t, const DisplayPacket *, unsigned);
#define log_v(...) ((void)0)
#include "producer.inc"

static DisplayPacket queue[3];
static size_t count;
static int xQueueSend(QueueHandle_t handle, const DisplayPacket *item, unsigned wait)
{
    assert(handle == queue && wait == 0);
    if (count == 3)
        return 0;
    queue[count++] = *item;
    return pdPASS;
}

int main()
{
    pushRxDisp("offline", 7);
    assert(!count);
    dispBuffer = queue;
    for (size_t n = 1; n <= 314; ++n)
    {
        count = 0;
        std::string rf(n, 'R');
        const std::string expected = rf.substr(0, 299);
        pushRxDisp(rf.data(), n);
        rf.assign(n, 'X');
        pushRxDisp("INET", 4);
        pushRxDisp("next", 4);
        pushRxDisp("full", 4);
        assert(count == 3 && !queue[0].text[expected.size()]);
        assert(queue[0].text == expected);
        assert(!strcmp(queue[1].text, "INET"));
        assert(!strcmp(queue[2].text, "next"));
    }
    puts("Display queue passed: 314 lengths, owned copies, zero wait and full queue");
}
