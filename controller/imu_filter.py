"""MPU-6050 attitude filter (reference implementation, mirrored in firmware imu_filter.h).

100 Hz complementary filter on FLU accel/gyro with two hardening steps the V5 firmware
lacked:
  * accelerometer gating: the accel correction is faded out when |a| differs from g
    (the robot is being pushed / a servo is jerking), so linear acceleration does not
    leak into the tilt estimate;
  * a separate low-pass gyro for the controller's damping terms (servo vibration).
The tare (mounting offset) is subtracted at the end.
"""
from __future__ import annotations

import math

G = 9.80665


class ImuFilter:
    def __init__(self, alpha=0.98, gate=0.12, gyro_lpf_hz=12.0):
        self.alpha = alpha          # gyro weight per 10 ms update (tau ~ 0.5 s)
        self.gate = gate            # accel trusted fully within +-gate*g of 1 g, zero beyond 2*gate
        self.gyro_lpf_hz = gyro_lpf_hz
        self.roll = self.pitch = 0.0
        self.tare_r = self.tare_p = 0.0
        self.g = [0.0, 0.0, 0.0]
        self.gf = [0.0, 0.0, 0.0]

    @staticmethod
    def acc_angles(a):
        ax, ay, az = a
        return math.atan2(ay, az), math.atan2(-ax, math.sqrt(ay * ay + az * az))

    def reset(self, acc, gyro):
        self.roll, self.pitch = self.acc_angles(acc)
        self.g = list(gyro)
        self.gf = list(gyro)

    def tare_from_current(self):
        self.tare_r, self.tare_p = self.roll, self.pitch

    def update(self, acc, gyro, dt):
        self.g = [float(gyro[0]), float(gyro[1]), float(gyro[2])]
        k = 1.0 - math.exp(-2.0 * math.pi * self.gyro_lpf_hz * dt)
        for i in range(3):
            self.gf[i] += k * (self.g[i] - self.gf[i])
        ar, ap = self.acc_angles(acc)
        n = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2) / G
        dev = abs(n - 1.0)
        w = 1.0 if dev <= self.gate else max(0.0, 1.0 - (dev - self.gate) / self.gate)
        beta = (1.0 - self.alpha) * w
        self.roll = (1.0 - beta) * (self.roll + self.g[0] * dt) + beta * ar
        self.pitch = (1.0 - beta) * (self.pitch + self.g[1] * dt) + beta * ap

    def output(self):
        """(roll, pitch, gx, gy, gz) after tare, filtered gyro."""
        return (self.roll - self.tare_r, self.pitch - self.tare_p, self.gf[0], self.gf[1], self.gf[2])
