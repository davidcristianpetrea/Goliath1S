// MPU-6050 driver + 100 Hz attitude task (core 0). The control loop reads a snapshot.
#pragma once
#include <Arduino.h>
#include <Wire.h>

#include "core/imu_filter.h"

// Axis mapping chip -> robot FLU (+x forward, +y left, +z up). Verify with `v` telemetry:
// chest forward -> pitch + (gy + while tilting); right side down -> roll + (gx + while tilting).
#ifndef IMU_SWAP_XY
#define IMU_SWAP_XY 0
#endif
#ifndef IMU_SIGN_X
#define IMU_SIGN_X (+1.0)
#endif
#ifndef IMU_SIGN_Y
#define IMU_SIGN_Y (+1.0)
#endif
#ifndef IMU_SIGN_Z
#define IMU_SIGN_Z (+1.0)
#endif

namespace imu {

static const int SDA_PIN = 21, SCL_PIN = 22;
static const uint32_t PERIOD_US = 10000;  // 100 Hz

struct Snapshot {
    double roll, pitch, gx, gy, gz;  // FLU, rad / rad/s, after tare
    double acc_norm;                 // |a| / g of the last sample
    uint32_t t_us;                   // time of last good sample
    uint32_t errors;
};

static uint8_t addr = 0x68;
static volatile bool ok = false;
static gf::ImuFilter filt;
static double gyro_bias[3] = {0, 0, 0};
static Snapshot snap = {};
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool req_tare = false, req_bias = false;
static volatile bool busy_cal = false;
static volatile uint32_t tare_seq = 0;  // incremented after every finished bias/tare

static bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission(true) == 0;
}

static bool initChip() {
    Wire.begin(SDA_PIN, SCL_PIN, 100000);
    Wire.setTimeOut(10);
    delay(40);
    for (uint8_t a : {(uint8_t)0x68, (uint8_t)0x69}) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            addr = a;
            writeReg(0x6B, 0x00);  // wake
            delay(20);
            writeReg(0x1A, 0x03);  // DLPF 44 Hz (same as the sim)
            writeReg(0x1B, 0x08);  // gyro +-500 dps
            writeReg(0x1C, 0x08);  // accel +-4 g
            delay(10);
            return true;
        }
    }
    return false;
}

// FLU accel (m/s^2) and gyro (rad/s), gyro bias NOT removed.
static bool readRaw(double a[3], double g[3]) {
    Wire.beginTransmission(addr);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, (uint8_t)14, (uint8_t)true) < 14) return false;
    int16_t r[7];
    for (int i = 0; i < 7; ++i) r[i] = (int16_t)((Wire.read() << 8) | Wire.read());
    const double ka = 9.80665 / 8192.0, kg = (M_PI / 180.0) / 65.5;
    double ax = r[0] * ka, ay = r[1] * ka, az = r[2] * ka;
    double gx = r[4] * kg, gy = r[5] * kg, gz = r[6] * kg;
#if IMU_SWAP_XY
    double t = ax; ax = ay; ay = t;
    t = gx; gx = gy; gy = t;
#endif
    a[0] = IMU_SIGN_X * ax; a[1] = IMU_SIGN_Y * ay; a[2] = IMU_SIGN_Z * az;
    g[0] = IMU_SIGN_X * gx; g[1] = IMU_SIGN_Y * gy; g[2] = IMU_SIGN_Z * gz;
    return true;
}

static bool still = true;  // last average() saw no motion

// Average n samples (robot must be still). Returns false if too few reads succeeded.
static bool average(int n, double a[3], double g[3]) {
    double sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0}, sg2[3] = {0, 0, 0};
    int got = 0;
    for (int i = 0; i < n; ++i) {
        double ra[3], rg[3];
        if (readRaw(ra, rg)) {
            for (int k = 0; k < 3; ++k) { sa[k] += ra[k]; sg[k] += rg[k]; sg2[k] += rg[k] * rg[k]; }
            ++got;
        }
        delay(5);
    }
    if (got < n / 2) return false;
    for (int k = 0; k < 3; ++k) { a[k] = sa[k] / got; g[k] = sg[k] / got; }
    still = true;
    for (int k = 0; k < 3; ++k)
        if (sg2[k] / got - g[k] * g[k] > 0.02 * 0.02) still = false;  // gyro std > ~1 deg/s: moved
    return true;
}

static void task(void*) {
    uint32_t next = micros();
    uint32_t last_good = micros();
    uint32_t streak = 0;
    for (;;) {
        if (req_bias || req_tare) {
            busy_cal = true;
            double a[3], g[3];
            if (average(200, a, g)) {   // ~1 s
                for (int k = 0; k < 3; ++k) gyro_bias[k] = g[k];
                const double z[3] = {0, 0, 0};
                filt.reset(a, z);
                if (req_tare) filt.tareFromCurrent();
            }
            req_bias = req_tare = false;
            busy_cal = false;
            tare_seq++;
            next = micros();
            last_good = micros();
        }
        double a[3], g[3];
        if (readRaw(a, g)) {
            streak = 0;
            const uint32_t now = micros();
            double dt = (uint32_t)(now - last_good) * 1e-6;  // real sample spacing
            if (dt < 0.002) dt = 0.002;
            if (dt > 0.05) dt = 0.05;
            last_good = now;
            for (int k = 0; k < 3; ++k) g[k] -= gyro_bias[k];
            filt.update(a, g, dt);
            double o[5];
            filt.output(o);
            portENTER_CRITICAL(&mux);
            snap.roll = o[0]; snap.pitch = o[1];
            snap.gx = o[2]; snap.gy = o[3]; snap.gz = o[4];
            snap.acc_norm = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) / gf::G;
            snap.t_us = now;
            portEXIT_CRITICAL(&mux);
        } else {
            portENTER_CRITICAL(&mux);
            snap.errors++;
            portEXIT_CRITICAL(&mux);
            if (++streak >= 5) {  // bus recovery (servo EMI can lock the I2C bus)
                Wire.end();
                Wire.begin(SDA_PIN, SCL_PIN, 100000);
                Wire.setTimeOut(10);
                streak = 0;
            }
        }
        next += PERIOD_US;
        const int32_t wait = (int32_t)(next - micros());
        if (wait > 0) {
            vTaskDelay(pdMS_TO_TICKS(wait / 1000 > 0 ? wait / 1000 : 1));
        } else {
            next = micros();  // overrun: resync
            vTaskDelay(1);
        }
    }
}

// Start the IMU. tare_r/tare_p: stored mounting offset (from `z`).
static bool begin(double tare_r, double tare_p) {
    ok = initChip();
    if (!ok) return false;
    double a[3], g[3];
    for (int tries = 0; tries < 3; ++tries) {
        if (average(200, a, g)) {
            for (int k = 0; k < 3; ++k) gyro_bias[k] = g[k];
            const double z[3] = {0, 0, 0};
            filt.reset(a, z);
            if (still) break;
        }
    }
    if (!still) Serial.println("[IMU] robot moved during gyro-bias measurement - run z later");
    filt.tare_r = tare_r;
    filt.tare_p = tare_p;
    xTaskCreatePinnedToCore(task, "imu", 4096, nullptr, 3, nullptr, 0);
    return true;
}

static Snapshot get() {
    portENTER_CRITICAL(&mux);
    Snapshot s = snap;
    portEXIT_CRITICAL(&mux);
    return s;
}

// Asynchronous tare (robot standing still on level ground in STAND): the IMU task averages
// ~1 s and zeroes the attitude while the control loop keeps running. Poll tareDone().
static bool startTare(uint32_t& seq) {
    if (!ok || req_tare || busy_cal) return false;
    seq = tare_seq;
    req_tare = true;
    return true;
}
static bool tareDone(uint32_t seq, double& r, double& p) {
    if (tare_seq == seq) return false;
    r = filt.tare_r;
    p = filt.tare_p;
    return true;
}

}  // namespace imu
