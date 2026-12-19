#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <thread>

using portMUX_TYPE = std::mutex;
#define portMUX_INITIALIZER_UNLOCKED {}
#define RTC_DATA_ATTR
#define ARDUINO_ISR_ATTR
#define portENTER_CRITICAL(m) (m)->lock()
#define portEXIT_CRITICAL(m) (m)->unlock()
#define portENTER_CRITICAL_ISR portENTER_CRITICAL
#define portEXIT_CRITICAL_ISR portEXIT_CRITICAL

constexpr int SENSOR_NUMBER = 3, SENSOR_RAIN = 11;
struct Sensor { bool enable; int port, type, address; };
static struct { Sensor sensor[SENSOR_NUMBER]; } config = {{
    {true, 3, 0, 0}, {true, 4, SENSOR_RAIN, 1}, {true, 5, 0, 2}
}};
static unsigned long sums[3];
static bool calibrating;
static int digitalRead(uint8_t) { return 1; }
static void sensorUpdate(int, double);
static void sensorUpdateSum(int, double);
#include "counter.inc"

static void sensorUpdate(int i, double value)
{
    assert(i != 1);
    sums[i] += value;
    if (i == 0 && calibrating)
        pulse_ch0();
}

static void sensorUpdateSum(int i, double value)
{
    assert(i == 1);
    sums[i] += value;
}

static void sample()
{
    sampleCounter(3, cnt0);
    sampleCounter(4, cnt1);
}

int main()
{
    pulse_ch0();
    getLOGIC(5);
    calibrating = true;
    sample();
    assert(sums[0] == 1 && sums[2] == 1);
    calibrating = false;
    sample();
    assert(sums[0] == 2);
    sums[0] = 0;

    constexpr int count = 100000;
    std::atomic<bool> done{false};
    std::thread producer([&] {
        for (int i = 0; i < count; ++i)
        {
            pulse_ch0();
            pulse_ch1();
        }
        done = true;
    });
    while (!done)
        sample();
    producer.join();
    sample();
    assert(sums[0] == count && sums[1] == count);
    puts("Pulse snapshots passed: 100000 per channel");
}
