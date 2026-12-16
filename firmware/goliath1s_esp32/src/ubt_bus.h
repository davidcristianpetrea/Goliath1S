// UBT-12HC serial bus driver (half-duplex, 115200 8N1, Serial2 RX=16 TX=17).
//
// Frame: FA AF id cmd d0 d1 d2 d3 sum ED, sum = (id+cmd+d0+d1+d2+d3) & 0xFF.
//   0x01 move:  d0 = angle deg, d1 = time/20 ms, d2 = 0, d3 = time/20 ms. ACK byte = 0xAA+id.
//   0x02 read:  RELEASES TORQUE. Reply FA AF id x .. pos@byte7 .. sum ED (x != 0x02).
//               Re-lock by sending a move with time 0 to the read angle.
// Timing measured on the robot: one move+ACK ~1.53 ms -> 16 servos ~24.5 ms per tick.
#pragma once
#include <Arduino.h>
#include "driver/uart.h"

namespace bus {

static const int RX_PIN = 16, TX_PIN = 17;
static const uint32_t BAUD = 115200;

struct Stats {
    uint8_t ack_ok = 0;
    uint16_t ack_mask = 0;
    float tx_ms = 0.0f;
    uint32_t ack_fail_total = 0;
};
static Stats stats;

static inline void begin() { Serial2.begin(BAUD, SERIAL_8N1, RX_PIN, TX_PIN); }

static inline void build(uint8_t* b, uint8_t id, uint8_t cmd, uint8_t d0 = 0, uint8_t d1 = 0,
                         uint8_t d2 = 0, uint8_t d3 = 0) {
    b[0] = 0xFA; b[1] = 0xAF; b[2] = id; b[3] = cmd;
    b[4] = d0; b[5] = d1; b[6] = d2; b[7] = d3;
    b[8] = (uint8_t)((b[2] + b[3] + b[4] + b[5] + b[6] + b[7]) & 0xFF);
    b[9] = 0xED;
}

static inline void flushRx() {
    while (Serial2.available()) Serial2.read();
}

// Move one servo and wait (<=1.5 ms) for its ACK. The TX echo of the single-wire bus is skipped.
static bool move(uint8_t id, uint8_t deg, uint16_t time_ms) {
    const uint8_t units = (uint8_t)constrain((int)((time_ms + 10) / 20), 0, 255);
    uint8_t pkt[10];
    build(pkt, id, 0x01, deg, units, 0x00, units);
    flushRx();
    Serial2.write(pkt, 10);
    uart_wait_tx_idle_polling(UART_NUM_2);
    const uint8_t ack = (uint8_t)(0xAA + id);
    int echo = 0;
    const uint32_t t0 = micros();
    while ((uint32_t)(micros() - t0) < 1500UL) {
        if (!Serial2.available()) continue;
        const uint8_t b = (uint8_t)Serial2.read();
        if (echo < 10 && b == pkt[echo]) { ++echo; continue; }
        if (b == ack) { delayMicroseconds(80); return true; }
    }
    delayMicroseconds(80);
    return false;
}

// Send 16 targets (ids[k], deg[k]) in the given order. Updates stats.
static void sendPose(const uint8_t ids[16], const uint8_t deg[16], uint16_t time_ms) {
    const uint32_t t0 = micros();
    uint8_t ok = 0;
    uint16_t mask = 0;
    for (int k = 0; k < 16; ++k) {
        if (move(ids[k], deg[k], time_ms)) {
            ++ok;
            mask |= (uint16_t)(1u << (ids[k] - 1));
        }
    }
    stats.ack_ok = ok;
    stats.ack_mask = mask;
    stats.ack_fail_total += 16 - ok;
    stats.tx_ms = (micros() - t0) * 0.001f;
}

// Read the position of one servo (degrees) or -1. RELEASES its torque (limp).
static int readPos(uint8_t id) {
    flushRx();
    uint8_t pkt[10];
    build(pkt, id, 0x02);
    Serial2.write(pkt, 10);
    uart_wait_tx_idle_polling(UART_NUM_2);
    uint8_t buf[24] = {};
    int n = 0;
    const uint32_t t0 = millis();
    while (millis() - t0 < 10 && n < (int)sizeof(buf)) {
        while (Serial2.available() && n < (int)sizeof(buf)) buf[n++] = (uint8_t)Serial2.read();
        delayMicroseconds(100);
    }
    for (int i = 0; i + 9 < n; ++i) {
        if (buf[i] != 0xFA || buf[i + 1] != 0xAF || buf[i + 2] != id || buf[i + 9] != 0xED ||
            buf[i + 3] == 0x02)
            continue;  // 0x02 at byte 3 = our own echo
        uint8_t s = 0;
        for (int o = 2; o <= 7; ++o) s += buf[i + o];
        if (buf[i + 8] == s) return buf[i + 7];
    }
    return -1;
}

// Release torque on all servos (the read command limps the servo). Retries each servo up
// to 3 times; returns a bit mask (bit id-1) of servos that never answered (may still hold torque).
static uint16_t limpAll() {
    uint16_t failed = 0;
    for (uint8_t id = 1; id <= 16; ++id) {
        bool ok = false;
        for (int tries = 0; tries < 3 && !ok; ++tries) {
            ok = readPos(id) >= 0;
            delayMicroseconds(300);
        }
        if (!ok) failed |= (uint16_t)(1u << (id - 1));
    }
    stats.ack_ok = 0;
    return failed;
}

}  // namespace bus
