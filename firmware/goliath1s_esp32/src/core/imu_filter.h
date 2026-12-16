// Goliath1S attitude filter - C++ port of controller/imu_filter.py (keep in lock-step).
// Complementary filter with accelerometer gating + low-passed gyro for damping terms.
#pragma once
#include <math.h>

namespace gf {

static const double G = 9.80665;

struct ImuFilter {
    double alpha = 0.98, gate = 0.12, gyro_lpf_hz = 12.0;
    double roll = 0.0, pitch = 0.0, tare_r = 0.0, tare_p = 0.0;
    double g[3] = {0, 0, 0}, gf[3] = {0, 0, 0};

    static void accAngles(const double a[3], double& r, double& p) {
        r = atan2(a[1], a[2]);
        p = atan2(-a[0], sqrt(a[1] * a[1] + a[2] * a[2]));
    }
    void reset(const double acc[3], const double gyro[3]) {
        accAngles(acc, roll, pitch);
        for (int i = 0; i < 3; ++i) g[i] = gf[i] = gyro[i];
    }
    void tareFromCurrent() {
        tare_r = roll;
        tare_p = pitch;
    }
    void update(const double acc[3], const double gyro[3], double dt) {
        for (int i = 0; i < 3; ++i) g[i] = gyro[i];
        const double k = 1.0 - exp(-2.0 * M_PI * gyro_lpf_hz * dt);
        for (int i = 0; i < 3; ++i) gf[i] += k * (g[i] - gf[i]);
        double ar, ap;
        accAngles(acc, ar, ap);
        const double n = sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]) / G;
        const double dev = fabs(n - 1.0);
        double w = 1.0;
        if (dev > gate) {
            w = 1.0 - (dev - gate) / gate;
            if (w < 0.0) w = 0.0;
        }
        const double beta = (1.0 - alpha) * w;
        roll = (1.0 - beta) * (roll + g[0] * dt) + beta * ar;
        pitch = (1.0 - beta) * (pitch + g[1] * dt) + beta * ap;
    }
    // roll, pitch (after tare), filtered gyro x, y, z
    void output(double out[5]) const {
        out[0] = roll - tare_r;
        out[1] = pitch - tare_p;
        out[2] = gf[0];
        out[3] = gf[1];
        out[4] = gf[2];
    }
};

}  // namespace gf
