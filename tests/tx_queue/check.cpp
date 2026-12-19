// Host-only tests. No GPIO, radio or network access.
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>
#include "digi_history.h"
#include "queue.h"

#define RF_MODE_AIS 3
#define portMAX_DELAY UINT32_MAX
#define log_w(...) ((void)0)
#define pdTRUE true
#define pdMS_TO_TICKS(ms) (ms)
using SemaphoreHandle_t = std::mutex *;
static std::mutex queueLock;
static SemaphoreHandle_t txQueueMutex = &queueLock;
static bool xSemaphoreTake(SemaphoreHandle_t lock, uint32_t wait)
{
    if (!wait)
        return lock->try_lock();
    lock->lock();
    return true;
}
static void xSemaphoreGive(SemaphoreHandle_t lock) { lock->unlock(); }

#ifdef RF2
static SemaphoreHandle_t xSemaphoreCreateMutex()
{
    static std::mutex radioLock;
    return &radioLock;
}
#include "rf2.inc"
static void APRS_sendTNC2Pkt2(uint8_t *data, size_t len)
{
    assert(tx2Enqueue(data, len));
}
#endif

static std::atomic<uint32_t> tick{3000};
static uint32_t millis() { return tick.load(); }
static uint32_t timeSleep;
std::atomic<bool> ax25_stateTx{false};
static bool rejectEncode;
static std::vector<std::string> rf;
static void APRS_sendTNC2Pkt(uint8_t *data, size_t len)
{
    assert(!ax25_stateTx);
    if (!rejectEncode)
    {
        rf.emplace_back(reinterpret_cast<char *>(data), len);
        ax25_stateTx = true;
    }
}

struct Socket
{
    bool up = true;
    std::string output;
    bool connected() const { return up; }
    size_t remaining = SIZE_MAX;
    void stop() { up = false; }
    size_t write(const char *buf, size_t n)
    {
        if (!up) return 0;
        if (n > remaining) n = remaining;
        remaining -= n;
        output.append(buf, n);
        return n;
    }
    size_t write(const char *buf) { return write(buf, strlen(buf)); }
    size_t write(const uint8_t *buf, size_t n) { return write(reinterpret_cast<const char *>(buf), n); }
    bool writeLine(const char *buf, size_t n)
    {
        if (write(buf, n) == n && write("\r\n") == 2) return true;
        stop();
        return false;
    }
    bool beginPacket(const char *, int) const { return up; }
    int endPacket() const { return up; }
};
static Socket aprsClient, aprsUDP;
static struct { unsigned txCount, dropCount; } status;
static struct {
    bool igate_en = true, rf_en = true, rf1_en = true, trk_en = false;
    int rf_mode = 1, rf1_mode = 1, aprs_port = 14580;
    unsigned tx_timeslot = 2000;
} config;
static txQueueType slots[PKGTXSIZE]{};
static txQueueType *txQueue = slots;

#include "queue.inc"

static const std::string line = "HS5TQA-1>APRS-2,WIDE1-1:>On air";
static bool push(const std::string &text, uint8_t dest = RF_CHANNEL,
                 int delay = 0, const DigiKey *key = nullptr)
{
    return pkgTxPush(text.c_str(), text.size(), delay, dest, key);
}

static void finish(bool success = true)
{
    assert(ax25_stateTx);
    aprs_tx_callback(success);
    ax25_stateTx = false;
}

static void pollAfter(uint32_t ms = 4000)
{
    tick += ms;
    pkgTxSend();
}

static void testQueue()
{
    assert(txIdle() && !push(line, 0) && !push("no header"));
    assert(!push(std::string(300, '>')));
    for (int i = 0; i < 11; ++i)
    {
        assert(push(line + std::to_string(i)));
        pollAfter(110);
        assert(rf.size() == size_t(i + 1) && !txIdle());
        finish();
        assert(txIdle());
        tick += 3890;
    }

    rf.clear();
    for (int i = 0; i < PKGTXSIZE; ++i)
        assert(push(line + std::to_string(i)));
    assert(!push(line));
    pollAfter();
    assert(push(line + "new"));
    finish();
    for (int i = 0; i < PKGTXSIZE; ++i)
    {
        pollAfter();
        finish();
        assert(rf[i] == line + std::to_string(i));
    }
    assert(txIdle() && rf.back() == line + "new");

    rf.clear();
    assert(push(line));
    pollAfter(60001);
    assert(txIdle() && rf.empty());
    tick = UINT32_MAX - 20;
    assert(push(line, RF_CHANNEL, 50));
    pollAfter(30);
    assert(!txIdle() && rf.empty());
    pollAfter(21);
    assert(rf.size() == 1);
    finish();
}

static void testDigi()
{
    AX25Msg packet{};
    strcpy(packet.src.call, "HS5TQA");
    packet.src.ssid = 1;
    strcpy(packet.dst.call, "APRS");
    packet.dst.ssid = 2;
    packet.len = 7;
    memcpy(packet.info, ">On air", packet.len);
    const auto key = DigiKey::from(packet);
    auto heard = [](const AX25Msg &msg) { return suppressDigi(msg, DigiKey::from(msg)); };

    // A different destination, SSID or payload cannot cancel the queued copy.
    assert(push(line, RF_CHANNEL, 700, &key));
    auto other = packet;
    other.dst.ssid = 3;
    assert(!heard(other) && !txIdle());
    other = packet;
    strcpy(other.dst.call, "APRSX");
    assert(!heard(other) && !txIdle());
    other = packet;
    other.src.ssid = 0;
    assert(!heard(other) && !txIdle());
    other = packet;
    other.info[6] = 'x';
    assert(!heard(other) && !txIdle());
    other = packet;
    other.rpt_count = 1;
    strcpy(other.rpt_list[0].call, "RELAY");
    assert(!heard(other) && txIdle());

    // Local traffic is neither cancelled nor recorded as a Digi transmission.
    assert(push(line));
    assert(!heard(packet) && !txIdle());
    pollAfter();
    finish();
    assert(!heard(packet));

    rejectEncode = true;
    assert(push(line, RF_CHANNEL, 0, &key));
    pollAfter();
    assert(txIdle() && !heard(packet));
    rejectEncode = false;

    assert(push(line, RF_CHANNEL, 0, &key));
    pollAfter();
    assert(heard(packet) && !txIdle());
    finish(false);
    assert(!heard(packet) && txIdle());

    // Start the 30 second window on completion, even across clock rollover.
    tick = UINT32_MAX - 50000;
    assert(push(line, RF_CHANNEL, 0, &key));
    pollAfter();
    tick += 35000;
    assert(heard(packet) && !txIdle());
    finish();
    assert(txIdle() && heard(other));
    other.dst.ssid = 3;
    assert(!heard(other));
    tick += 29999;
    assert(heard(packet));
    tick += 1;
    assert(!heard(packet));
}

#ifdef RF2
static void dequeueSecondRadio(bool start)
{
    size_t len = 0;
    assert(tx2IsPending() && APRS_rf2TxBusy() && !txIdle());
    uint8_t *data = tx2Dequeue(&len, start);
    assert(data && len == line.size() && !memcmp(data, line.data(), len));
    free(data);
    assert(!tx2IsPending() && APRS_rf2TxBusy() == start);
}
#endif

static void testDestinations()
{
    rf.clear();
    aprsClient.up = false;
    assert(push(line, RF_CHANNEL | INET_CHANNEL | RF2_CHANNEL));
    pollAfter();
    assert(rf.size() == 1 && rf.front() == line && !txIdle());
    finish();
#ifdef RF2
    dequeueSecondRadio(true);
#else
    assert(!push(line, RF2_CHANNEL));
#endif
    // A short TCP payload write must retain only the Internet destination.
    aprsClient.up = true;
    aprsClient.remaining = 4;
    pollAfter();
    assert(!aprsClient.up && !txIdle() && aprsClient.output == line.substr(0, 4));
    pollAfter();
    assert(!txIdle() && rf.size() == 1);
    aprsClient = Socket{};
    pollAfter();
    assert(aprsClient.output == line + "\r\n" && rf.size() == 1);
#ifdef RF2
    assert(!txIdle() && !tx2IsPending());
    config.rf1_en = false;
    assert(txIdle());
    config.rf1_en = true;
    rf2TxActive = false;
    assert(push(line, RF2_CHANNEL));
    pollAfter();
    dequeueSecondRadio(false);
    assert(txIdle());
    // A contended RF2 mutex is busy, even if the pending slot looks empty.
    std::lock_guard<std::mutex> held(*tx2Mutex);
    std::thread observer([] { assert(!txIdle()); });
    observer.join();
#endif
}

static void testRetry()
{
    assert(txIdle());
    config.rf_en = false;
    ax25_stateTx = true;
    assert(txIdle());
    aprsClient = Socket{};
    aprsClient.remaining = line.size() + 1;
    assert(push(line, RF_CHANNEL | INET_CHANNEL));
    pollAfter();
    assert(!aprsClient.up && !txIdle() && aprsClient.output == line + "\r");
    aprsClient = Socket{};
    pollAfter();
    assert(txIdle() && aprsClient.output == line + "\r\n");
    config.rf_en = true;
    assert(!txIdle());
    ax25_stateTx = false;
    assert(txIdle());
}

static void testConcurrentProducers()
{
    config.tx_timeslot = 0;
    rf.clear();
    std::atomic<int> done{0};
    auto producer = [&](int id) {
        for (int i = 0; i < 1000; ++i)
        {
            const auto text = line + std::to_string(id * 1000 + i);
            while (!push(text))
                std::this_thread::yield();
        }
        ++done;
    };
    std::thread a(producer, 0), b(producer, 1);
    while (done < 2 || !txIdle())
    {
        pollAfter(2);
        if (ax25_stateTx)
            finish();
    }
    a.join();
    b.join();
    std::set<std::string> seen(rf.begin(), rf.end());
    assert(rf.size() == 2000 && seen.size() == 2000);
    for (int i = 0; i < 2000; ++i)
        assert(seen.count(line + std::to_string(i)));
}

int main()
{
    testQueue();
    testDigi();
    testDestinations();
    testRetry();
    testConcurrentProducers();
#ifdef RF2
    constexpr int radios = 2;
#else
    constexpr int radios = 1;
#endif
    printf("PASS slots=%d radios=%d queue/digi/expiry/retry/sleep/concurrent=2000\n",
           PKGTXSIZE, radios);
}
