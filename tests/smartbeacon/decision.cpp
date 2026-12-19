#include "smartbeacon.h"
#include <cassert>
#include <cstdio>

static struct {
    unsigned trk_lspeed = 5, trk_hspeed = 80, trk_minangle = 25;
    unsigned trk_mininterval = 5, trk_maxinterval = 120, trk_slowinterval = 300;
} config;
static uint8_t SB_SPEED, EVENT_TX_POSITION;
static int16_t last_heading, SB_HEADING;
static uint16_t tx_interval, trk_interval = 15;
static unsigned tx_counter;
#include "decision.inc"

static bool turn(int from, int to, unsigned seconds, unsigned speed = 40)
{
    last_heading = from;
    SB_HEADING = to;
    SB_SPEED = speed;
    tx_counter = seconds;
    EVENT_TX_POSITION = 0;
    smartbeacon();
    assert(last_heading == from);
    return EVENT_TX_POSITION == 3;
}

int main()
{
    assert(!turn(350, 15, 6) && tx_interval == 30);
    assert(!turn(350, 16, 5) && tx_interval == 5);
    assert(turn(350, 16, 6) && turn(16, 350, 6));
    assert(turn(350, 30, 6) && turn(0, 180, 6));
    assert(!turn(359, 0, 6));
    assert(!turn(350, 30, 6, 5) && tx_interval == 300);
    assert(!turn(350, 30, 6, 80) && tx_interval == 120);
    puts("SmartBeacon decision boundaries passed");
}
