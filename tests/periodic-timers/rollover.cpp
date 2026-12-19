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

// Advance a 64-bit reference clock across three full 32-bit wraps.
// Check the instant before each deadline and restart from the actual wakeup.
static void checkLongRun(uint32_t interval)
{
    MillisTimer timer;
    constexpr uint64_t duration = 180ULL * 86400000;
    uint64_t started = 0;
    unsigned count = 0;
    timer.restart(0, interval);
    while (started + interval <= duration)
    {
        const uint64_t deadline = started + interval;
        const uint64_t wakeup = deadline + count % 37;
        assert(!timer.due(static_cast<uint32_t>(deadline - 1)));
        assert(timer.due(static_cast<uint32_t>(wakeup)));
        timer.restart(static_cast<uint32_t>(wakeup), interval);
        assert(!timer.due(static_cast<uint32_t>(wakeup)));
        ++count;
        started = wakeup;
    }
    assert(started <= duration && started + interval > duration);
    printf("180 days, interval %u ms: %u restarts\n", interval, count);
}

int main()
{
    const uint32_t intervals[] = {2000, 5000, 10000, 60000, 86400000};
    for (uint32_t interval : intervals)
    {
        checkLongRun(interval);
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
