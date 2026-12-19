#pragma once

// Host substitutes for the firmware globals, String and TX queue.
#include <AX25.h>
#include <string>
#include <string.h>

#define RF_MODE_OFF 0
#define RF_MODE_LoRa 1
#define RF_MODE_G3RUH 2
#define RF_MODE_AIS 3
#define RF_MODE_GFSK 4
#define FILTER_MESSAGE (1 << 2)
#define INET_CHANNEL (1 << 1)
#define log_d(...) ((void)0)

struct Configuration
{
    bool rf_en = true;
    uint8_t rf_mode = RF_MODE_LoRa;
    bool inet2rf = false;
    uint16_t inet2rfFilter = FILTER_MESSAGE;
    char igate_mycall[10] = "HS5TQA";
    uint8_t igate_ssid = 12;
    char igate_object[10] = "WX SITE";
};

struct txQueueType { char Info[300]; };

extern bool allocationOK;

class String : public std::string
{
public:
    bool reserve(size_t size)
    {
        if (allocationOK)
            std::string::reserve(size);
        return allocationOK;
    }
    bool concat(char ch) { push_back(ch); return true; }
    bool concat(uint8_t n) { append(std::to_string(n)); return true; }
    bool concat(const char *s) { append(s); return true; }
    bool concat(const char *s, size_t n) { append(s, n); return true; }
};

int igateProcess(AX25Msg &packet);
bool pkgTxPush(const char *data, size_t size, int delay, uint8_t channel);
