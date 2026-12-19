#pragma once
#include <cassert>
#include <cstddef>
#include <cstdint>

struct SPIClass {};
constexpr int MSBFIRST = 1, SPI_MODE0 = 0;
struct SPISettings {
    SPISettings(int hz, int order, int mode) {
        assert(hz == 2000000 && order == MSBFIRST && mode == SPI_MODE0);
    }
};

inline int detaches = 0, lastPin = -1;
inline int digitalPinToInterrupt(int pin) { return pin; }
inline void detachInterrupt(int pin) {
    assert(pin >= 0);
    ++detaches;
    lastPin = pin;
}
