#pragma once
#include "Arduino.h"
#define RADIOLIB_NC UINT32_MAX
#define RADIOLIB_SX127X_RXCONTINUOUS 0

inline int hals, modules, chips, created, destroyed;
struct ArduinoHal {
    SPIClass &bus;
    ArduinoHal(SPIClass &spi, SPISettings) : bus(spi) { ++hals; }
    ~ArduinoHal() { assert(hals > modules); --hals; }
};

struct Module {
    ArduinoHal *hal;
    int cs, irq, reset, gpio;
    Module(ArduinoHal *h, int c, int i, int r, int g)
        : hal(h), cs(c), irq(i), reset(r), gpio(g) { ++modules; }
    ~Module() { assert(modules > chips); --modules; }
};

template<int Model>
struct Chip {
    Module *mod;
    explicit Chip(Module *m) : mod(m) { ++chips; ++created; }
    ~Chip() { --chips; ++destroyed; }
    int sleep() { return Model; }
    size_t getPacketLength(bool) { return mod->cs; }
    int setDataShaping(uint8_t) { return 0; }
    int transmit(uint8_t*, size_t, uint8_t) { return 0; }
    int startTransmit(uint8_t*, size_t, uint8_t) { return 0; }
    int finishTransmit() { return 0; }
    int scanChannel() { return 0; }
    int readData(uint8_t*, size_t) { return 0; }
    float getSNR() { return 0; }
    int setSyncWord(uint8_t*, uint8_t) { return 0; }
    int setFrequency(float) { return 0; }
    void setRfSwitchPins(uint32_t, uint32_t) {}
};
using SX1272 = Chip<1272>; using SX1273 = Chip<1273>;
using SX1276 = Chip<1276>; using SX1278 = Chip<1278>; using SX1279 = Chip<1279>;
using SX1262 = Chip<1262>; using SX1268 = Chip<1268>;
using SX1280 = Chip<1280>; using SX1281 = Chip<1281>; using SX1282 = Chip<1282>;
