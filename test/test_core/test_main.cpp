// Unit tests for src/core/ (the Arduino-free maths). Run on this computer:
//   pio test -e native

#include <unity.h>
#include <math.h>
#include <string.h>
#include "Angle.h"
#include "MeltyMath.h"
#include "CalTable.h"
#include "RcInput.h"
#include "Config.h"

void setUp() {}
void tearDown() {}

// ─── Angle ───────────────────────────────────────────────────────────────────

static void test_wrapAngle() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f,          wrapAngle(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f,          wrapAngle(1.0f + TWO_PI_F));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, TWO_PI_F - 1,  wrapAngle(-1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f,          wrapAngle(0.5f + 5 * TWO_PI_F));
    for (float a = -20.0f; a < 20.0f; a += 0.37f) {
        float w = wrapAngle(a);
        TEST_ASSERT_TRUE(w >= 0.0f && w < TWO_PI_F);
    }
}

// ─── Melty motor split ───────────────────────────────────────────────────────

static void test_halfTurn() {
    TEST_ASSERT_TRUE (isWithinHalfTurn(0.0f, 0.0f));
    TEST_ASSERT_TRUE (isWithinHalfTurn(1.5f, 0.0f));            // 86° away
    TEST_ASSERT_FALSE(isWithinHalfTurn(1.65f, 0.0f));           // 95° away
    TEST_ASSERT_TRUE (isWithinHalfTurn(TWO_PI_F - 1.5f, 0.0f)); // wraps
    TEST_ASSERT_FALSE(isWithinHalfTurn(PI_F, 0.0f));
}

static void test_noStick_bothEqual() {
    MotorPair m = meltyMotors(0, 0, 0.6f, 1.0f, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, m.left);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, m.right);
}

static void test_throttleDeadbandAndClamp() {
    MotorPair m = meltyMotors(0, 1, 0.04f, 0, false);   // below 0.05 → off
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.right);
    m = meltyMotors(0, 0, 1.7f, 0, false);               // above 1 → 1
    TEST_ASSERT_EQUAL_FLOAT(1.0f, m.left);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, m.right);
}

// For any input: the average is the throttle, nothing goes above 1, and when
// the motors differ the low side stays at or above MOTOR_MIN_THROTTLE (lower
// commands would be dropped by Motor::on).
static void test_invariants() {
    for (float t = 0.05f; t <= 1.0f; t += 0.05f)
        for (float x = -1; x <= 1; x += 0.25f)
            for (float y = -1; y <= 1; y += 0.25f)
                for (float th = 0; th < TWO_PI_F; th += 0.4f)
                    for (int rev = 0; rev < 2; rev++) {
                        MotorPair m = meltyMotors(x, y, t, th, rev);
                        TEST_ASSERT_FLOAT_WITHIN(1e-5f, t, (m.left + m.right) / 2);
                        TEST_ASSERT_TRUE(fmaxf(m.left, m.right) <= 1.0f + 1e-6f);
                        if (fabsf(m.left - m.right) > 1e-6f)
                            TEST_ASSERT_TRUE(fminf(m.left, m.right) >= MOTOR_MIN_THROTTLE - 1e-6f);
                        TEST_ASSERT_TRUE(fabsf(m.left - m.right) <= MAX_DRIVE_MAGNITUDE + 1e-6f);
                    }
}

static void test_fullStickGap() {
    // Mid throttle, full stick: the gap is exactly MAX_DRIVE_MAGNITUDE.
    MotorPair m = meltyMotors(0, 1, 0.5f, 0, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, MAX_DRIVE_MAGNITUDE, fabsf(m.left - m.right));
}

static void test_halfTurnSwapsSides() {
    // Forward stick: facing forward → right motor high; half a turn later → left high.
    MotorPair a = meltyMotors(0, 1, 0.5f, 0.0f, false);
    MotorPair b = meltyMotors(0, 1, 0.5f, PI_F, false);
    TEST_ASSERT_TRUE(a.right > a.left);
    TEST_ASSERT_TRUE(b.left  > b.right);
}

static void test_reversedMirrors() {
    // Mirror the whole scene left-to-right: CW spin becomes CCW, the left and
    // right wheels swap, and the stick's x flips. The estimated angle counts up
    // in both spin directions, so a CW robot at estimated angle θ mirrors to a
    // CCW robot at the same θ. The mirrored robot must push the mirrored way:
    // same commands with left and right swapped.
    for (float th = 0.05f; th < TWO_PI_F; th += 0.3f)
        for (float x = -1; x <= 1; x += 0.5f)
            for (float y = -1; y <= 1; y += 0.5f) {
                MotorPair cw  = meltyMotors( x, y, 0.5f, th, false);
                MotorPair ccw = meltyMotors(-x, y, 0.5f, th, true);
                TEST_ASSERT_FLOAT_WITHIN(1e-5f, cw.left,  ccw.right);
                TEST_ASSERT_FLOAT_WITHIN(1e-5f, cw.right, ccw.left);
            }
}

// ─── Calibration table ───────────────────────────────────────────────────────

static AxisCal emptyCal() { AxisCal c; memset(&c, 0, sizeof(c)); return c; }

static void test_calEmptyIsIdentityMinusZero() {
    AxisCal c = emptyCal();
    c.zeroOffset = 0.5f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 9.5f, calApply(c, 10.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, calInterpolate(c, 3.0f));
}

static void test_calInterpolate() {
    AxisCal c = emptyCal();
    calInsert(c, 100.0f, 0.10f);
    calInsert(c,  50.0f, 0.00f);
    TEST_ASSERT_EQUAL_UINT8(2, c.len);
    TEST_ASSERT_EQUAL_FLOAT(50.0f, c.table[0].g);               // kept sorted
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.00f, calInterpolate(c, 10.0f));    // below → first
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.05f, calInterpolate(c, 75.0f));    // middle
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.10f, calInterpolate(c, 300.0f));   // above → last
    // Applied symmetrically to negative readings.
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -78.75f, calApply(c, -75.0f));
}

static void test_calInsertFullEvictsOldest() {
    AxisCal c = emptyCal();
    for (int i = 0; i < ACCEL_CAL_POINTS; i++) calInsert(c, 10.0f * (i + 1), 0.01f * i);
    TEST_ASSERT_EQUAL_UINT8(ACCEL_CAL_POINTS, c.len);
    calInsert(c, 35.0f, 0.5f);   // overwrites ring slot 0 (g=10), then re-sorts
    TEST_ASSERT_EQUAL_UINT8(ACCEL_CAL_POINTS, c.len);
    TEST_ASSERT_EQUAL_UINT8(1, c.evictPos);
    for (int i = 1; i < c.len; i++) TEST_ASSERT_TRUE(c.table[i - 1].g <= c.table[i].g);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, c.table[0].g);                // 10 is gone
}

// ─── RC input ────────────────────────────────────────────────────────────────

// Pack 16 × 11-bit values the way a CRSF transmitter does (LSB first).
static void packChannels(const uint16_t* raw, uint8_t* out) {
    memset(out, 0, 22);
    for (int ch = 0; ch < 16; ch++)
        for (int b = 0; b < 11; b++)
            if (raw[ch] & (1 << b)) {
                int bit = ch * 11 + b;
                out[bit / 8] |= (uint8_t)(1 << (bit % 8));
            }
}

static void test_crsfUnpack() {
    uint16_t in[16], out[16];
    uint8_t  payload[22];
    for (int i = 0; i < 16; i++) in[i] = (uint16_t)((i * 131 + 172) & 0x7FF);
    in[0] = 0; in[15] = 0x7FF;
    packChannels(in, payload);
    crsfUnpackChannels(payload, out);
    TEST_ASSERT_EQUAL_UINT16_ARRAY(in, out, 16);
}

static void test_crsfCrc() {
    // Standard CRC-8/DVB-S2 check value.
    const uint8_t s[] = "123456789";
    TEST_ASSERT_EQUAL_HEX8(0xBC, crsfCrc8(s, 9));
}

// The Teensy core's integer map(), copied from cores/teensy4/wiring.h, as the
// reference the receiver used before.
static long teensyMap(long x, long in_min, long in_max, long out_min, long out_max) {
    long in_range = in_max - in_min, out_range = out_max - out_min;
    if (in_range == 0) return out_min + out_range / 2;
    long num = (x - in_min) * out_range;
    if (out_range >= 0) num += in_range / 2; else num -= in_range / 2;
    long result = num / in_range + out_min;
    if (out_range >= 0) { if (in_range * num < 0) return result - 1; }
    else                { if (in_range * num >= 0) return result + 1; }
    return result;
}

static void test_crsfRawToUs_matchesTeensyMap() {
    for (int raw = 0; raw <= 0x7FF; raw++) {
        long ref = teensyMap(raw, CRSF_RAW_MIN, CRSF_RAW_MAX, RC_MIN, RC_MAX);
        if (ref < RC_MIN) ref = RC_MIN;
        if (ref > RC_MAX) ref = RC_MAX;
        TEST_ASSERT_EQUAL_UINT16((uint16_t)ref, crsfRawToUs((uint16_t)raw));
    }
    TEST_ASSERT_EQUAL_UINT16(1000, crsfRawToUs(CRSF_RAW_MIN));
    TEST_ASSERT_EQUAL_UINT16(1500, crsfRawToUs(CRSF_RAW_MID));
    TEST_ASSERT_EQUAL_UINT16(2000, crsfRawToUs(CRSF_RAW_MAX));
}

static void test_sticks() {
    TEST_ASSERT_EQUAL_FLOAT( 0.0f, rcStick(1500));
    TEST_ASSERT_EQUAL_FLOAT( 1.0f, rcStick(2000));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, rcStick(900));     // clamped
    TEST_ASSERT_EQUAL_FLOAT( 0.5f, rcThrottle(1500));
    TEST_ASSERT_EQUAL_FLOAT( 0.0f, rcThrottle(950));  // clamped
    TEST_ASSERT_EQUAL_FLOAT( 0.0f,  rcDeadband( 0.04f, 0.05f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, rcDeadband( 1.0f, 0.05f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.5f, rcDeadband(-0.525f, 0.05f));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_wrapAngle);
    RUN_TEST(test_halfTurn);
    RUN_TEST(test_noStick_bothEqual);
    RUN_TEST(test_throttleDeadbandAndClamp);
    RUN_TEST(test_invariants);
    RUN_TEST(test_fullStickGap);
    RUN_TEST(test_halfTurnSwapsSides);
    RUN_TEST(test_reversedMirrors);
    RUN_TEST(test_calEmptyIsIdentityMinusZero);
    RUN_TEST(test_calInterpolate);
    RUN_TEST(test_calInsertFullEvictsOldest);
    RUN_TEST(test_crsfUnpack);
    RUN_TEST(test_crsfCrc);
    RUN_TEST(test_crsfRawToUs_matchesTeensyMap);
    RUN_TEST(test_sticks);
    return UNITY_END();
}
