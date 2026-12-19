#pragma once

#include <variant>
#include "RadioHal.hpp"
#include "../../include/config.h"

// One fixed storage area per physical radio. Reconstruct in place so a reset
// also clears the chip's cached settings, even when the model has not changed.
class RadioSlot {
    std::variant<std::monostate, RadioHal<SX1272>, RadioHal<SX1273>,
                 RadioHal<SX1276>, RadioHal<SX1278>, RadioHal<SX1279>,
                 RadioHal<SX1262>, RadioHal<SX1268>, RadioHal<SX1280>,
                 RadioHal<SX1281>, RadioHal<SX1282>> driver;
    // Only meaningful while driver holds a radio. Keep the empty slot in BSS.
    int8_t interruptPin = 0;

    static bool isSX127x(uint8_t type)
    {
        return type >= RF_SX1272 && type <= RF_SX1279;
    }

public:
    static bool usesFifo(uint8_t type, uint8_t mode, int8_t dio1)
    {
        return isSX127x(type) && dio1 > -1 &&
               (mode == RF_MODE_G3RUH || mode == RF_MODE_GFSK);
    }

    void clear()
    {
        if (std::holds_alternative<std::monostate>(driver))
            return;
        if (interruptPin >= 0)
            detachInterrupt(digitalPinToInterrupt(interruptPin));
        driver.emplace<std::monostate>();
    }

    IRadioHal *configure(SPIClass &spi, uint8_t type, bool fifo,
                         int8_t cs, int8_t dio0, int8_t reset, int8_t dio1)
    {
        clear();
        // SX127x uses DIO0 for packets or DIO1 for FIFO service.
        // SX126x/SX128x use DIO1 for packets and the other pin for BUSY.
        interruptPin = isSX127x(type) && !fifo ? dio0 : dio1;
        switch (type)
        {
        case RF_SX1272: return &driver.emplace<RadioHal<SX1272>>(spi, cs, dio0, reset, dio1);
        case RF_SX1273: return &driver.emplace<RadioHal<SX1273>>(spi, cs, dio0, reset, dio1);
        case RF_SX1276: return &driver.emplace<RadioHal<SX1276>>(spi, cs, dio0, reset, dio1);
        case RF_SX1278: return &driver.emplace<RadioHal<SX1278>>(spi, cs, dio0, reset, dio1);
        case RF_SX1279: return &driver.emplace<RadioHal<SX1279>>(spi, cs, dio0, reset, dio1);
        case RF_SX1262: return &driver.emplace<RadioHal<SX1262>>(spi, cs, dio1, reset, dio0);
        case RF_SX1280: return &driver.emplace<RadioHal<SX1280>>(spi, cs, dio1, reset, dio0);
        case RF_SX1281: return &driver.emplace<RadioHal<SX1281>>(spi, cs, dio1, reset, dio0);
        case RF_SX1282: return &driver.emplace<RadioHal<SX1282>>(spi, cs, dio1, reset, dio0);
        case RF_SX1268:
        default: return &driver.emplace<RadioHal<SX1268>>(spi, cs, dio1, reset, dio0);
        }
    }
};
