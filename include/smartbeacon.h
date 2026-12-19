#pragma once

#include <stdint.h>

// Both GPS courses are in whole degrees. Take the shorter arc across north.
constexpr int headingChangeDegrees(int16_t previous, int16_t current)
{
    const int delta = previous > current ? previous - current : current - previous;
    return delta > 180 ? 360 - delta : delta;
}
