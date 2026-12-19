#pragma once

#include <stdint.h>

// Initially due. Unsigned elapsed time handles millis() wrapping through zero.
class MillisTimer
{
    uint32_t startedMs = 0;
    uint32_t intervalMs = 0;

public:
    void restart(uint32_t nowMs, uint32_t delayMs)
    {
        startedMs = nowMs;
        intervalMs = delayMs;
    }

    bool due(uint32_t nowMs) const
    {
        return nowMs - startedMs >= intervalMs;
    }
};
