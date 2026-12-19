#include "millis_timer.h"
#include <assert.h>
#include <stdio.h>

static void checkInterval(uint32_t start, uint32_t interval)
{
    MillisTimer timer;
    assert(timer.due(start));
    timer.restart(start, interval);
    assert(!timer.due(start));
    assert(!timer.due(start + interval - 1));
    assert(timer.due(start + interval));
    assert(timer.due(start + interval + 1));
}

int main()
{
    const uint32_t intervals[] = {2000, 5000, 10000, 60000, 86400000};
    for (uint32_t interval : intervals)
    {
        checkInterval(0, interval);
        checkInterval(0x80000000u - interval / 2, interval);
        checkInterval(0u - interval, interval); // Expire exactly at zero.
        checkInterval(0u - interval / 2, interval);
    }

    // First stack report runs at the first maintenance tick, then once a minute.
    MillisTimer maintenance, stackLog;
    const uint32_t boot = UINT32_MAX - 25000;
    maintenance.restart(boot, 10000);
    for (uint32_t elapsed = 0; elapsed <= 130000; elapsed += 10)
    {
        const uint32_t now = boot + elapsed;
        const bool tick = elapsed != 0 && elapsed % 10000 == 0;
        assert(maintenance.due(now) == tick);
        if (!tick)
            continue;
        maintenance.restart(now, 10000);
        assert(stackLog.due(now) == (elapsed % 60000 == 10000));
        if (stackLog.due(now))
            stackLog.restart(now, 60000);
    }

    // A failed NTP attempt replaces the daily timer with a retry after the wait.
    MillisTimer ntp;
    const uint32_t online = UINT32_MAX - 8000;
    assert(ntp.due(online)); // PPP without a prior WiFi connection.
    ntp.restart(online, 2000);
    ntp.restart(online + 2000, 86400000);
    ntp.restart(online + 6000, 5000);
    assert(!ntp.due(online + 10999));
    assert(ntp.due(online + 11000));
    ntp.restart(online + 11000, 86400000);
    assert(!ntp.due(online + 11001));
    assert(ntp.due(online + 11000 + 86400000));
    puts("Periodic timer rollover tests passed");
}
