// Goliath1S leg kinematics - C++ port of controller/kinematics.py (keep in lock-step).
// Pure C++ (no Arduino), double precision so it matches the Python reference to ~1e-9.
#pragma once
#include <math.h>

namespace gk {

static const double HIP_ROLL_Y = 0.02933;
static const double HIP_ROLL_Z = -0.06159;
static const double HIP_PITCH_X = -0.03008;
static const double ROLL_TO_PITCH = 0.04582;
static const double ANKLE_TO_ROLL = 0.03553;
static const double ROLL_LAT_OFFSET = 0.00664;
static const double THIGH_X = 0.00031;
static const double THIGH_Z = 0.04698;
static const double SHANK = 0.05921;
static const double SOLE_Y_OUT = 0.02193;
static const double FOOT_HALF_WID = 0.03990;

static inline double THIGH() { return sqrt(THIGH_X * THIGH_X + THIGH_Z * THIGH_Z); }
static inline double THIGH_ANG() { return atan2(-THIGH_X, THIGH_Z); }
static const double ANKLE0_Y = HIP_ROLL_Y - ROLL_LAT_OFFSET;
static const double ANKLE0_Z = HIP_ROLL_Z - (ROLL_TO_PITCH + THIGH_Z + SHANK + ANKLE_TO_ROLL);

static inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

struct FootTarget {
    double x, y, z, roll, pitch;
};

// side = +1 left, -1 right. out[5] = hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll
static inline bool legIK(const FootTarget& t, int side, double out[5]) {
    const double s = side > 0 ? 1.0 : -1.0;
    const double y_out = s * t.y - HIP_ROLL_Y;
    const double z_rel = t.z - HIP_ROLL_Z;
    const double r2 = y_out * y_out + z_rel * z_rel;
    const double d = ROLL_LAT_OFFSET;
    double L2 = r2 - d * d;
    if (L2 < 1e-9) L2 = 1e-9;
    const double L = sqrt(L2);
    const double beta = atan2(y_out, -z_rel);
    const double hip_roll = beta + atan2(d, L);

    const double px = t.x - HIP_PITCH_X + ANKLE_TO_ROLL * sin(t.pitch);
    const double pz = -(L - ROLL_TO_PITCH - ANKLE_TO_ROLL * cos(t.pitch));
    const double a = THIGH(), b = SHANK;
    const double d2 = px * px + pz * pz;
    double c = (d2 - a * a - b * b) / (2.0 * a * b);
    const bool reachable = (c >= -1.0 && c <= 1.0);
    c = clampd(c, -1.0, 1.0);
    const double gamma = acos(c);
    const double psi = atan2(-px, -pz);
    const double beta1 = psi - atan2(b * sin(gamma), a + b * cos(gamma));
    const double hip_pitch = beta1 - THIGH_ANG();
    const double knee = gamma + THIGH_ANG();
    out[0] = hip_roll;
    out[1] = hip_pitch;
    out[2] = knee;
    out[3] = t.pitch - hip_pitch - knee;
    out[4] = s * t.roll - hip_roll;
    return reachable;
}

}  // namespace gk
