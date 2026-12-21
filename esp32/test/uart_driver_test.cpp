// Host test: J1850Uart driver <-> real STM32 protocol.c (stubbed serial + bus)
#include <stdio.h>
#include <string.h>
#include <deque>
#include <vector>
extern "C" {
#include "protocol.h"
}
#include "J1850Uart.h"

static std::deque<uint8_t> toDev, toHost;
static uint32_t now_ms;
static J1850 bus; static SerialPort sp; static ProtocolParser parser;
static std::vector<std::vector<uint8_t>> sentOnBus;
static bool busFail, deviceDead;
static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("  FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

extern "C" {
int Serial_available(SerialPort *) { return !toDev.empty(); }
int Serial_read(SerialPort *) { int b = toDev.front(); toDev.pop_front(); return b; }
size_t Serial_write(SerialPort *, const uint8_t *b, size_t n) { for (size_t i = 0; i < n; i++) toHost.push_back(b[i]); return n; }
void J1850_setRxEnabled(J1850 *b, int e) { b->rxEnabled = e; }
bool J1850_send(J1850 *, uint8_t *m, int n) { if (busFail || n >= 12) return false; sentOnBus.push_back(std::vector<uint8_t>(m, m + n)); return true; }
}

static uint8_t crc(const uint8_t *p, int n) { return J1850Uart::crc(p, n); }
/* what j1850vpw.c send_to_serial() emits for a received frame */
static void busFrame(std::vector<uint8_t> d) {
    if (!bus.rxEnabled) return;
    d.push_back(crc(d.data(), (int)d.size()));
    toHost.push_back(2); toHost.push_back((uint8_t)(1 + d.size())); toHost.push_back(0x10);
    for (auto b : d) toHost.push_back(b);
    toHost.push_back(3);
}

/* fake ECU: answers mode 01 PID 0C and mode 22 */
static size_t ecuSeen;
static void deviceStep() {
    if (deviceDead) { toDev.clear(); return; }
    Protocol_process(&parser, &sp, &bus);
    while (ecuSeen < sentOnBus.size()) {
        auto &r = sentOnBus[ecuSeen++];
        if (r.size() >= 5 && r[0] == 0x68 && r[1] == 0x6A && r[3] == 0x01 && r[4] == 0x0C) busFrame({0x48, 0x6B, 0x10, 0x41, 0x0C, 0x1A, 0xF8});
        if (r.size() >= 6 && r[0] == 0x6C && r[1] == 0x10 && r[3] == 0x22) busFrame({0x6C, 0xF1, 0x10, 0x62, r[4], r[5], 0x55});
    }
}

struct FakeT : J1850Uart::Transport {
    void write(const uint8_t *p, size_t n) override { for (size_t i = 0; i < n; i++) toDev.push_back(p[i]); }
    int read() override { if (toHost.empty()) return -1; int b = toHost.front(); toHost.pop_front(); return b; }
    uint32_t millis() override { return now_ms; }
    void idle() override { now_ms++; deviceStep(); }
};

static int nframes; static void count(const J1850Uart::Frame &, void *) { nframes++; }

int main() {
    Protocol_init(&parser);
    FakeT t; J1850Uart dev(t);

    printf("identify + RX mode\n");
    CHECK(dev.begin(), "begin");
    CHECK(bus.rxEnabled == 1, "RX mode on in firmware");

    printf("functional request, RPM\n");
    uint8_t req[] = {0x68, 0x6A, 0xF1, 0x01, 0x0C};
    J1850Uart::Frame rsp[2];
    int n = dev.request(req, sizeof req, 100, rsp, 2);
    CHECK(n == 1 && rsp[0].len == 8 && rsp[0].crcOk() && ((rsp[0].data[5] << 8 | rsp[0].data[6]) / 4) == 1726, "rpm n=%d", n);
    CHECK(sentOnBus.size() == 1 && sentOnBus[0].size() == 5, "frame on bus without CRC");

    printf("200 physical requests with unrelated broadcast traffic\n");
    int ok = 0;
    for (int i = 0; i < 200; i++) {
        busFrame({0x88, 0xFE, 0x10, 0x12, (uint8_t)i});       /* chatter before */
        uint8_t r2[] = {0x6C, 0x10, 0xF1, 0x22, 0x11, (uint8_t)i};
        nframes = 0;
        n = dev.request(r2, 6, 50, rsp, 1, count, nullptr);
        if (n == 1 && rsp[0].data[5] == (uint8_t)i) ok++;
    }
    CHECK(ok == 200, "answered %d/200", ok);

    printf("NACK, too long, garbage resync\n");
    busFail = true;
    CHECK(dev.send(req, sizeof req) == J1850Uart::NACK, "NACK on bus failure");
    busFail = false;
    uint8_t big[12] = {0};
    CHECK(dev.send(big, 12) == J1850Uart::BAD_ARG, "12 data bytes refused by driver");
    for (uint8_t g : {0x55, 0x02, 0x09, 0x10, 0x01, 0xAA, 0x03, 0xFF}) toHost.push_back(g);   /* noise + broken frame */
    busFrame({0x48, 0x6B, 0x10, 0x41, 0x0D, 0x20});
    J1850Uart::Frame f;
    bool got = false;
    for (int k = 0; k < 10 && !got; k++) got = dev.readFrame(f);
    CHECK(got && f.data[4] == 0x0D && f.crcOk(), "frame after garbage parsed");
    CHECK(dev.framingErrors() > 0, "garbage counted (%u)", dev.framingErrors());

    printf("RX mode off stops forwarding\n");
    CHECK(dev.setRxMode(false) == J1850Uart::OK && bus.rxEnabled == 0, "rx off");
    busFrame({0x88, 0xFE, 0x10, 0x12, 0x00});
    CHECK(!dev.readFrame(f), "nothing forwarded");
    dev.setRxMode(true);

    printf("fuzz: 2000 frames with 0-6 random noise bytes between them\n");
    {
        uint32_t rs = 99; auto rnd = [&]() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; };
        int good = 0;
        for (int i = 0; i < 2000; i++) {
            int nz = rnd() % 7;
            for (int k = 0; k < nz; k++) { uint8_t z = (uint8_t)rnd(); if (z == 0x03) z = 0x04; toHost.push_back(z); }
            busFrame({0x88, 0xFE, 0x10, (uint8_t)(i >> 8), (uint8_t)i});
            while (dev.readFrame(f)) if (f.len == 6 && f.crcOk() && f.data[0] == 0x88 && (f.data[3] << 8 | f.data[4]) == i) good++;
        }
        while (dev.readFrame(f)) {}
        printf("  recovered %d/2000\n", good);
        CHECK(good >= 1990, "recovered %d", good);
    }

    printf("dead device\n");
    deviceDead = true;
    CHECK(dev.send(req, sizeof req, 50) == J1850Uart::TIMEOUT, "timeout");
    CHECK(!dev.identify(50), "identify fails");

    printf("\n%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
