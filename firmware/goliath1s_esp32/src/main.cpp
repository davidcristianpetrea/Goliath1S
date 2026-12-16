/*
 * Goliath1S firmware v6 - classical balance + omnidirectional walking.
 *
 * Hardware: AZ-Delivery ESP32-WROOM-32, 16x UBTech UBT-12HC (Serial2 RX=16 TX=17),
 *           MPU-6050 (I2C SDA=21 SCL=22).
 *
 * The controller (src/core/controller.h) is a line-by-line port of controller/core.py and
 * is proven identical on target by the golden-vector self test (`T`). Every number it uses
 * is in Params (src/core/params.h, generated from controller/params.py) and can be read
 * and changed over serial without reflashing.
 *
 * Serial commands (115200 baud, one per line):
 *   P            pose: the robot moves itself (slowly, 2 s) to straight legs and holds it
 *   s            stand: moves itself (1.5 s) to the balance stance, then balances
 *   w / x        start walking / stop walking (finish the step, then stand)
 *   c vx vy wz   walk command (m/s, m/s, rad/s), e.g. "c 0.04 0 0"
 *   f b a d q e  shortcuts: forward, back, left, right, turn left, turn right (also start walking)
 *   l            limp (torque off) - always safe
 *   v            telemetry on/off (20 Hz)
 *   z            tare IMU (robot standing calm on level ground in STAND), then W
 *   C            calibrate leg zeros: robot limp, legs held straight (docs/hardware_bringup.md)
 *   r            read all servo positions (limp only; reading releases torque)
 *   l            is safe at any time; P and s never need the robot posed by hand
 *   p            print all params      =name value   set a param
 *   W            save params + calibration + tare to flash      R  reset to defaults
 *   T            self test (golden vectors from the Python reference)
 *   ?            help
 */
#include <Arduino.h>
#include <Preferences.h>

#include "core/controller.h"
#include "core/golden.h"
#include "core/robot_map.h"
#include "imu.h"
#include "ubt_bus.h"

static const uint32_t CTRL_PERIOD_US = 50000;  // 20 Hz, must equal Params::dt
static const uint16_t MOVE_TIME_MS = 40;       // servo interpolation time per tick
// Transmit order: alternate legs so both sides get new targets at the same time, arms last.
static const uint8_t TX_ORDER[16] = {0, 5, 1, 6, 2, 7, 3, 8, 4, 9, 10, 13, 11, 14, 12, 15};
static const uint32_t STORE_VERSION = 6;

static gc::Controller ctrl;
static Params params;               // live parameter set (saved with W)
static double zero_deg[16];         // servo degrees at q = 0 (calibration)
static double tare_r = 0.0, tare_p = 0.0;
static bool telemetry = false;
static bool stale_warned = false;
static uint8_t last_deg[16];
static uint32_t next_tick = 0;
static float loop_ms = 0.0f, comp_ms = 0.0f;
static bool taring = false;
static uint32_t tare_seq = 0;
static bool held = false;           // servos hold a pose sent by P or s (reading would drop it)
static bool stand_pending = false;  // s: waiting for the slow move to finish
static uint32_t stand_at_ms = 0;
static double stand_q[16];
static Preferences prefs;

// ---------------------------------------------------------------- mapping
static uint8_t toServoDeg(int j, double q) {
    const JointMap& m = JOINT_MAP[j];
    if (!isfinite(q)) return last_deg[j] ? last_deg[j] : (uint8_t)lround(zero_deg[j]);  // never chase NaN
    double d = zero_deg[j] + m.sign * q * (180.0 / M_PI);
    long r = lround(d);
    if (r < m.min_deg) r = m.min_deg;
    if (r > m.max_deg) r = m.max_deg;
    return (uint8_t)r;
}
static double toQ(int j, double deg) { return (deg - zero_deg[j]) * JOINT_MAP[j].sign * (M_PI / 180.0); }

static void sendQ(const double* q) {
    uint8_t ids[16], deg[16];
    for (int k = 0; k < 16; ++k) {
        const int j = TX_ORDER[k];
        ids[k] = JOINT_MAP[j].id;
        deg[k] = toServoDeg(j, q[j]);
        last_deg[j] = deg[k];
    }
    bus::sendPose(ids, deg, MOVE_TIME_MS);
}

// Send one pose with the servo's own interpolation over `ms` (up to 5 s). The servo starts
// from wherever it is, so no position read is needed (a read would release its torque).
static uint8_t moveSlow(const double* q, uint16_t ms) {
    uint8_t ok = 0;
    for (int k = 0; k < 16; ++k) {
        const int j = TX_ORDER[k];
        const uint8_t d = toServoDeg(j, q[j]);
        last_deg[j] = d;
        bool acked = bus::move(JOINT_MAP[j].id, d, ms);
        if (!acked) { delay(2); acked = bus::move(JOINT_MAP[j].id, d, ms); }
        if (acked) ++ok;
        else Serial.printf("[WARN] %s (id %u) did not answer
", JOINT_MAP[j].label, JOINT_MAP[j].id);
    }
    return ok;
}

// ---------------------------------------------------------------- storage
static void loadDefaults() {
    params = Params();
    for (int j = 0; j < 16; ++j) zero_deg[j] = JOINT_MAP[j].zero_deg;
    tare_r = tare_p = 0.0;
}

static void load() {
    loadDefaults();
    prefs.begin("goliath", true);
    if (prefs.getUInt("ver", 0) == STORE_VERSION) {
        if (prefs.getUInt("psig", 0) == PARAM_LAYOUT_SIG && prefs.getBytesLength("params") == sizeof(Params))
            prefs.getBytes("params", &params, sizeof(Params));
        else
            Serial.println("[NVS] stored params are from another firmware layout - using compiled defaults");
        if (prefs.getBytesLength("zero") == sizeof(zero_deg)) prefs.getBytes("zero", zero_deg, sizeof(zero_deg));
        tare_r = prefs.getDouble("tare_r", 0.0);
        tare_p = prefs.getDouble("tare_p", 0.0);
        Serial.println("[NVS] loaded params, calibration and tare");
    } else {
        Serial.println("[NVS] nothing stored (or old version) - using defaults. Calibrate: C, z, W");
    }
    prefs.end();
    params.dt = CTRL_PERIOD_US * 1e-6;
}

static void save() {
    prefs.begin("goliath", false);
    prefs.putUInt("ver", STORE_VERSION);
    prefs.putUInt("psig", PARAM_LAYOUT_SIG);
    prefs.putBytes("params", &params, sizeof(Params));
    prefs.putBytes("zero", zero_deg, sizeof(zero_deg));
    prefs.putDouble("tare_r", tare_r);
    prefs.putDouble("tare_p", tare_p);
    prefs.end();
    Serial.println("[NVS] saved");
}

static void resetStore() {
    prefs.begin("goliath", false);
    prefs.clear();
    prefs.end();
    loadDefaults();
    params.dt = CTRL_PERIOD_US * 1e-6;
    ctrl.prm = params;
    Serial.println("[NVS] cleared, defaults active (IMU tare applies after reboot)");
}

// ---------------------------------------------------------------- actions
static void goLimp(const char* why) {
    ctrl.limp();
    held = false;
    stand_pending = false;
    const uint16_t failed = bus::limpAll();
    Serial.printf("[MODE] LIMP (%s)\n", why);
    if (failed) Serial.printf("[WARN] servos not confirmed limp (mask 0x%04x) - send l again / check bus\n", failed);
}

static bool readAll(double deg[16], bool verbose) {
    bool all = true;
    for (int j = 0; j < 16; ++j) {
        const int d = bus::readPos(JOINT_MAP[j].id);
        delayMicroseconds(300);
        if (d < 0) {
            all = false;
            deg[j] = NAN;
        } else {
            deg[j] = d;
        }
        if (verbose)
            Serial.printf("  %-17s id %2u  deg %4d  zero %6.1f  q %+6.1f deg\n", JOINT_MAP[j].label,
                          JOINT_MAP[j].id, d, zero_deg[j], d < 0 ? 0.0 : toQ(j, d) * 180.0 / M_PI);
    }
    return all;
}

static bool idleOrLimp() { return ctrl.mode == gc::MODE_IDLE || ctrl.mode == gc::MODE_LIMP; }

// P: straight legs (q = 0, the calibrated zero pose), arms at rest. Holds torque.
static void poseStraight() {
    if (!idleOrLimp()) { Serial.println("already standing - l first"); return; }
    double q[16] = {0};
    ctrl.arms(q, 0, 0, 0, 0);
    stand_pending = false;
    const uint8_t ok = moveSlow(q, 2000);
    held = true;
    Serial.printf("[POSE] straight pose, 2 s (%u/16 servos answered). Holding. s = stand, l = limp
", ok);
}

// s: move to the balance stance in 1.5 s, then start the controller there.
static void standUp() {
    if (!idleOrLimp()) { Serial.println("already standing"); return; }
    ctrl.prm = params;
    ctrl.stanceQ(stand_q, params.stand_crouch, params.torso_pitch);
    ctrl.arms(stand_q, 0, 0, 0, 0);
    const uint8_t ok = moveSlow(stand_q, 1500);
    if (ok < 16) {
        Serial.printf("[STAND] only %u/16 servos answered - holding the pose, not balancing. "
                      "Check power/cables, then s again (l = limp)
", ok);
        held = true;
        return;
    }
    held = true;
    stand_pending = true;
    stand_at_ms = millis() + 1600;
    Serial.println("[STAND] moving to the stance (1.5 s)...");
}

static void calibrate() {
    if (held) { Serial.println("[CAL] refused: the robot is holding a pose - l first (reading drops it)"); return; }
    if (ctrl.mode != gc::MODE_IDLE && ctrl.mode != gc::MODE_LIMP) {
        Serial.println("[CAL] refused: limp the robot first (l)");
        return;
    }
    Serial.println("[CAL] reading leg zero pose: legs straight, knees locked, feet flat & parallel,");
    Serial.println("      hips square (robot hanging or held upright). Arms keep their default zeros.");
    double deg[16];
    readAll(deg, false);
    for (int j = 0; j < 10; ++j) {
        if (isnan(deg[j])) {
            Serial.printf("[CAL] FAILED: %s did not answer - nothing changed\n", JOINT_MAP[j].label);
            return;
        }
        if (fabs(deg[j] - JOINT_MAP[j].zero_deg) > 15.0) {
            Serial.printf("[CAL] FAILED: %s reads %.0f, factory zero %.0f (>15 deg off) - wrong pose?\n",
                          JOINT_MAP[j].label, deg[j], JOINT_MAP[j].zero_deg);
            return;
        }
    }
    for (int j = 0; j < 10; ++j) {
        Serial.printf("  %-17s %6.1f -> %6.1f  (%+5.1f)\n", JOINT_MAP[j].label, zero_deg[j], deg[j],
                      deg[j] - zero_deg[j]);
        zero_deg[j] = deg[j];
    }
    Serial.println("[CAL] new zeros active. W to save.");
}

// ---------------------------------------------------------------- params UI
static double* paramPtr(Params& p, const char* name) {
    for (int i = 0; i < PARAM_COUNT; ++i)
        if (strcmp(PARAM_TABLE[i].name, name) == 0)
            return (double*)((uint8_t*)&p + PARAM_TABLE[i].offset);
    return nullptr;
}

static void printParams() {
    for (int i = 0; i < PARAM_COUNT; ++i) {
        const double v = *(const double*)((const uint8_t*)&params + PARAM_TABLE[i].offset);
        Serial.printf("%-20s %.6g\n", PARAM_TABLE[i].name, v);
    }
}

static void setParam(const char* line) {
    char name[40];
    double v;
    if (sscanf(line, "%39s %lf", name, &v) != 2 || !isfinite(v)) {
        Serial.println("usage: =name value (finite number)");
        return;
    }
    if (strcmp(name, "dt") == 0) {
        Serial.println("dt is fixed by the loop (0.05)");
        return;
    }
    double* p = paramPtr(params, name);
    if (!p) {
        Serial.printf("unknown param '%s'\n", name);
        return;
    }
    *p = v;
    *paramPtr(ctrl.prm, name) = v;  // controller keeps its own copy (balance/gait point to it)
    Serial.printf("%s = %.6g\n", name, v);
}

// ---------------------------------------------------------------- self test
// NaN-aware running max: a NaN/inf difference forces a failure (fmax would drop it).
static inline void accErr(double& e, double d) {
    if (!(d <= e)) e = isfinite(d) ? d : INFINITY;
}

static void selfTest() {
    if (ctrl.mode == gc::MODE_STAND || ctrl.mode == gc::MODE_WALK || ctrl.mode == gc::MODE_RAMP) {
        Serial.println("[TEST] refused while the robot is active");
        return;
    }
    const uint32_t t0 = micros();
    double e_ik = 0.0, e_f = 0.0, e_c = 0.0;
    int bad_mode = 0;
    for (int i = 0; i < GOLDEN_IK_N; ++i) {
        const double* r = GOLDEN_IK[i];
        gk::FootTarget t = {r[1], r[2], r[3], r[4], r[5]};
        double q[5];
        const bool ok = gk::legIK(t, (int)r[0], q);
        for (int k = 0; k < 5; ++k) accErr(e_ik, fabs(q[k] - r[6 + k]));
        if (ok != (r[11] > 0.5)) e_ik = 1.0;
    }
    {
        static gf::ImuFilter f;
        f = gf::ImuFilter();
        const double a0[3] = {0.3, -0.2, 9.79}, z[3] = {0, 0, 0};
        f.reset(a0, z);
        f.tareFromCurrent();
        for (int i = 0; i < GOLDEN_FILTER_N; ++i) {
            const double* r = GOLDEN_FILTER[i];
            f.update(&r[0], &r[3], 0.01);
            double o[5];
            f.output(o);
            for (int k = 0; k < 5; ++k) accErr(e_f, fabs(o[k] - r[6 + k]));
        }
    }
    {
        static gc::Controller c;
        Params gp;
        gp.rec_enable = 1.0;  // golden trace exercises the recovery-step path
        c.init(gp);
        double q0[16] = {0};
        c.requestStand(q0);
        for (int i = 0; i < GOLDEN_CTRL_N; ++i) {
            const double* r = GOLDEN_CTRL[i];
            if (i == 140) { c.requestWalk(true); c.setCmd(0.04, 0.0, 0.0); }
            if (i == 175) c.setCmd(0.0, 0.02, 0.2);
            if (i == 205) c.requestWalk(false);
            gc::Imu im = {r[0], r[1], r[2], r[3], r[4]};
            const double* q = c.step(im);
            if ((int)c.mode != (int)r[5]) ++bad_mode;
            for (int k = 0; k < 16; ++k) accErr(e_c, fabs(q[k] - r[6 + k]));
        }
    }
    const bool pass = e_ik < 1e-9 && e_f < 1e-9 && e_c < 1e-7 && bad_mode == 0;
    Serial.printf("[TEST] IK max err %.2e | filter %.2e | controller %.2e (mode mismatches %d) | %.1f ms\n",
                  e_ik, e_f, e_c, bad_mode, (micros() - t0) * 1e-3);
    Serial.println(pass ? "[TEST] PASS - firmware computes the same numbers as the Python reference"
                        : "[TEST] FAIL - do not run the robot; firmware and reference disagree");
}

// ---------------------------------------------------------------- serial
static void help() {
    Serial.println(
        "P pose straight | s stand | w walk | x stop | c vx vy wz | f b a d q e | l limp | v telemetry | z tare | C calibrate\n"
        "r read servos | p params | =name value | W save | R reset | T self test | ? help");
}

static void handleLine(char* line) {
    while (*line == ' ') ++line;
    if (!*line) return;
    const char c = line[0];
    if (c == '=') { setParam(line + 1); return; }
    if (c == 'c' && line[1] == ' ') {
        double vx = 0, vy = 0, wz = 0;
        if (sscanf(line + 2, "%lf %lf %lf", &vx, &vy, &wz) != 3 || !isfinite(vx) || !isfinite(vy) ||
            !isfinite(wz)) {
            Serial.println("usage: c vx vy wz (three finite numbers)");
            return;
        }
        ctrl.setCmd(vx, vy, wz);
        Serial.printf("[CMD] vx %.3f vy %.3f wz %.3f\n", vx, vy, wz);
        return;
    }
    if (line[1] == 0 && strchr("fbadqe", c)) {
        static const double S[6][3] = {{0.04, 0, 0}, {-0.03, 0, 0}, {0, 0.02, 0},
                                       {0, -0.02, 0}, {0, 0, 0.3}, {0, 0, -0.3}};
        const double* v = S[strchr("fbadqe", c) - "fbadqe"];
        if (ctrl.mode != gc::MODE_STAND && ctrl.mode != gc::MODE_WALK) { Serial.println("stand first (s)"); return; }
        ctrl.setCmd(v[0], v[1], v[2]);
        ctrl.requestWalk(true);
        Serial.printf("[CMD] vx %.3f vy %.3f wz %.3f\n", v[0], v[1], v[2]);
        return;
    }
    switch (c) {
        case 's': standUp(); break;
        case 'P': poseStraight(); break;
        case 'w':
            if (ctrl.mode == gc::MODE_STAND || ctrl.mode == gc::MODE_WALK) {
                ctrl.requestWalk(true);
                Serial.println("[MODE] walk requested");
            } else {
                Serial.println("stand first (s)");
            }
            break;
        case 'x': ctrl.requestWalk(false); ctrl.setCmd(0, 0, 0); Serial.println("[MODE] stopping"); break;
        case 'l': goLimp("user"); break;
        case 'v': telemetry = !telemetry; break;
        case 'z':
            if (ctrl.mode != gc::MODE_STAND) { Serial.println("tare only in STAND, calm, level ground"); break; }
            if (!imu::ok) { Serial.println("IMU not available"); break; }
            if (!imu::startTare(tare_seq)) { Serial.println("tare already running"); break; }
            taring = true;
            Serial.println("[IMU] taring ~1 s, keep still...");
            break;
        case 'C': calibrate(); break;
        case 'r': {
            if (held || !idleOrLimp()) { Serial.println("limp first (l) - reading releases torque"); break; }
            double d[16];
            readAll(d, true);
            break;
        }
        case 'p': printParams(); break;
        case 'W':
            if (ctrl.mode == gc::MODE_WALK || ctrl.mode == gc::MODE_RAMP) { Serial.println("stop first (x)"); break; }
            save();
            break;
        case 'R':
            if (ctrl.mode != gc::MODE_IDLE && ctrl.mode != gc::MODE_LIMP) { Serial.println("limp first (l)"); break; }
            resetStore();
            break;
        case 'T': selfTest(); break;
        case '?': help(); break;
        default: Serial.printf("unknown '%s' (? for help)\n", line);
    }
}

static void pollSerial() {
    static char buf[96];
    static int n = 0;
    static bool overflow = false;
    while (Serial.available()) {
        const char ch = (char)Serial.read();
        if (ch == '\r') continue;
        if (ch == '\n') {
            if (overflow) Serial.println("[ERR] line too long - ignored");
            else { buf[n] = 0; handleLine(buf); }
            n = 0;
            overflow = false;
        } else if (n < (int)sizeof(buf) - 1) {
            buf[n++] = ch;
        } else {
            overflow = true;  // drop the rest of this line, never run a fragment
        }
    }
}

// ---------------------------------------------------------------- main loop
void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== Goliath1S v6 (classical balance + walking) ===");
    load();
    ctrl.init(params);
    bus::begin();
    delay(50);
    bus::limpAll();
    Serial.println("[IMU] init (keep still ~1 s)...");
    if (!imu::begin(tare_r, tare_p)) Serial.println("[ERR] MPU-6050 not found - balance disabled");
    help();
    next_tick = micros();
}

void loop() {
    pollSerial();
    if ((int32_t)(micros() - next_tick) < 0) return;
    const uint32_t t0 = micros();
    loop_ms = (t0 - (next_tick - CTRL_PERIOD_US)) * 1e-3f;
    next_tick += CTRL_PERIOD_US;
    if ((int32_t)(t0 - next_tick) > 0) next_tick = t0 + CTRL_PERIOD_US;  // overrun: resync

    const imu::Snapshot s = imu::get();
    gc::Imu in = {s.roll, s.pitch, s.gx, s.gy, s.gz};
    // signed: a sample taken after t0 (IMU task on the other core) is fresh, not 71 minutes old
    const bool stale = !imu::ok || (int32_t)(t0 - s.t_us) > 200000;
    if (taring && imu::tareDone(tare_seq, tare_r, tare_p)) {
        taring = false;
        Serial.printf("[IMU] tare roll %+.2f pitch %+.2f deg%s (W to save)\n", tare_r * 180 / M_PI,
                      tare_p * 180 / M_PI, imu::still ? "" : " - MOVED during tare, repeat z");
    }
    if (stale) {
        // Open-loop stance (statically stable) rather than limping a standing robot; never walk
        // blind. Fall detection needs the IMU, so it is unavailable until the IMU recovers.
        in = {0, 0, 0, 0, 0};
        if (ctrl.mode == gc::MODE_WALK) ctrl.requestWalk(false);
        if (!stale_warned && (ctrl.mode == gc::MODE_STAND || ctrl.mode == gc::MODE_WALK)) {
            Serial.println("[WARN] IMU stale - balance off, walking stopped");
            stale_warned = true;
        }
    } else {
        stale_warned = false;
    }

    if (stand_pending && (int32_t)(millis() - stand_at_ms) >= 0) {
        stand_pending = false;
        ctrl.requestStand(stand_q);  // already there: the ramp is a no-op, balance starts
        Serial.println("[MODE] STAND (balancing). f b a d = walk, x = stop, l = limp");
    }
    const gc::Mode before = ctrl.mode;
    if (before == gc::MODE_IDLE || before == gc::MODE_LIMP) {
        if (telemetry)
            Serial.printf("T %s r %+.2f p %+.2f gx %+.2f gy %+.2f |a| %.3f\n", gc::MODE_NAMES[before],
                          in.roll * 180 / M_PI, in.pitch * 180 / M_PI, in.gx, in.gy, s.acc_norm);
        return;
    }
    const double* q = ctrl.step(in);
    comp_ms = (micros() - t0) * 1e-3f;
    if (ctrl.mode == gc::MODE_LIMP) {
        goLimp(before == gc::MODE_LIMP ? "user" : "fall detected");
        return;
    }
    if (ctrl.mode != before) Serial.printf("[MODE] %s -> %s\n", gc::MODE_NAMES[before], gc::MODE_NAMES[ctrl.mode]);
    sendQ(q);
    if (telemetry) {
        Serial.printf("T %s r %+.2f p %+.2f gx %+.2f gy %+.2f ph %.2f amp %.2f ack %u tx %.1f c %.2f dt %.1f%s\n",
                      gc::MODE_NAMES[ctrl.mode], in.roll * 180 / M_PI, in.pitch * 180 / M_PI, in.gx, in.gy,
                      ctrl.gait.phase, ctrl.gait.amp, bus::stats.ack_ok, bus::stats.tx_ms, comp_ms, loop_ms,
                      ctrl.ik_ok ? "" : " IK!");
    }
}
