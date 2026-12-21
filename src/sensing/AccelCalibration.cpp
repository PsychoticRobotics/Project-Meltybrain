#include "AccelCalibration.h"
#include <EEPROM.h>

// ─── EEPROM layout ───────────────────────────────────────────────────────────
//
//  Offset  Size   Content
//  ──────  ─────  ────────────────────────────────────────────────────────────
//  0       1 B    Sentinel byte A (ACCEL_CAL_SENTINEL_A = 0xAC)
//  1       1 B    Sentinel byte B (ACCEL_CAL_SENTINEL_B = 0xC4)
//  2       72 B   x-axis AxisCal, sensor 0
//  74      72 B   x-axis AxisCal, sensor 1
//  146     72 B   y-axis AxisCal, sensor 0
//  218     72 B   y-axis AxisCal, sensor 1
//  290     72 B   z-axis AxisCal, sensor 0
//  362     72 B   z-axis AxisCal, sensor 1
//  ──────  ─────
//  Total   434 B  (Teensy 4.0 provides 1 080 B of emulated EEPROM)
//
// The six AxisCal blocks are the _cal[3][2] array copied as-is.

static constexpr uint16_t ADDR_SENTINEL = ACCEL_CAL_EEPROM_BASE;
static constexpr uint16_t ADDR_CAL      = ADDR_SENTINEL + 2;

static const char AXIS_NAMES[3] = {'x', 'y', 'z'};

// ─── Table helpers ───────────────────────────────────────────────────────────

/** Linear interpolation between the two surrounding table entries. */
static float interpolate(const AxisCal& c, float absG) {
    if (c.len == 0)                  return 0.0f;
    if (absG <= c.table[0].g)        return c.table[0].factor;
    if (absG >= c.table[c.len-1].g)  return c.table[c.len-1].factor;

    for (uint8_t i = 1; i < c.len; i++) {
        if (absG <= c.table[i].g) {
            float span = c.table[i].g - c.table[i-1].g;
            if (span < 1e-6f) return c.table[i].factor;  // guard: duplicate G value
            float t = (absG - c.table[i-1].g) / span;
            return c.table[i-1].factor + t * (c.table[i].factor - c.table[i-1].factor);
        }
    }
    return 0.0f;  // unreachable with correct len/table state
}

/** (raw − zeroOffset) × (1 + interpolated factor). */
static float applyAxis(const AxisCal& c, float rawG) {
    float g = rawG - c.zeroOffset;
    if (c.len > 0) g *= (1.0f + interpolate(c, fabsf(g)));
    return g;
}

static void sortedInsert(AxisCal& c, float g, float factor) {
    if (c.len < ACCEL_CAL_POINTS) {
        // Find the correct sorted position.
        uint8_t pos = c.len;
        for (uint8_t i = 0; i < c.len; i++) {
            if (g < c.table[i].g) { pos = i; break; }
        }
        // Shift entries right to open a slot.
        for (uint8_t i = c.len; i > pos; i--) {
            c.table[i] = c.table[i-1];
        }
        c.table[pos] = {g, factor};
        c.len++;
    } else {
        // Table full: overwrite the ring-buffer slot then re-sort in-place.
        // Ring eviction means we cycle through positions 0→7→0, replacing the
        // "oldest" entry rather than the nearest-G entry — same strategy as
        // PotatoMelt.  For 8 entries an insertion sort is negligible.
        c.table[c.evictPos] = {g, factor};
        c.evictPos = (c.evictPos + 1) % ACCEL_CAL_POINTS;

        for (uint8_t i = 1; i < c.len; i++) {
            CalPoint key = c.table[i];
            int8_t   j   = (int8_t)i - 1;
            while (j >= 0 && c.table[j].g > key.g) {
                c.table[j+1] = c.table[j];
                j--;
            }
            c.table[j+1] = key;
        }
    }
}

// ─── Persistence ─────────────────────────────────────────────────────────────

void AccelCalibrationManager::load() {
    uint8_t s0 = EEPROM.read(ADDR_SENTINEL);
    uint8_t s1 = EEPROM.read(ADDR_SENTINEL + 1);

    if (s0 != ACCEL_CAL_SENTINEL_A || s1 != ACCEL_CAL_SENTINEL_B) {
        reset();
        Serial.printf("[AccelCal] EEPROM blank or stale (sentinel %02X %02X) — neutral defaults.\n",
                      s0, s1);
        return;
    }

    EEPROM.get(ADDR_CAL, _cal);
    // Bounds-check lengths in case of partial EEPROM corruption.
    for (auto& axis : _cal)
        for (AxisCal& c : axis)
            c.len = min(c.len, ACCEL_CAL_POINTS);

    Serial.print("[AccelCal] Loaded —");
    for (uint8_t s = 0; s < 2; s++) {
        Serial.printf(" S%u:", s);
        for (uint8_t a = 0; a < 3; a++)
            Serial.printf(" %c(zero=%.3fg %upts)", AXIS_NAMES[a], _cal[a][s].zeroOffset, _cal[a][s].len);
    }
    Serial.println();
}

// Same as EEPROM.put() (only changed bytes are written), but runs idle()
// after each byte. On Teensy 4 every changed byte is a flash write, so a full
// save can take a long time; this keeps the caller's motor frames going.
template <typename T>
static void putWithIdle(int addr, const T& value, void (*idle)()) {
    const uint8_t* p = (const uint8_t*)&value;
    for (size_t i = 0; i < sizeof(T); i++) {
        EEPROM.update(addr + i, p[i]);
        if (idle) idle();
    }
}

void AccelCalibrationManager::save(void (*idle)()) {
    putWithIdle(ADDR_CAL, _cal, idle);
    // Sentinel last, so a save cut short by a power loss reads back as
    // "stale" (neutral defaults) instead of half-written tables.
    EEPROM.update(ADDR_SENTINEL,     ACCEL_CAL_SENTINEL_A);
    EEPROM.update(ADDR_SENTINEL + 1, ACCEL_CAL_SENTINEL_B);

    Serial.printf("[AccelCal] Saved to EEPROM (%u + %u correction pts).\n",
                  _cal[X][0].len, _cal[X][1].len);
}

void AccelCalibrationManager::reset() {
    for (auto& axis : _cal) {
        for (AxisCal& c : axis) {
            c.zeroOffset = 0.0f;
            c.len        = 0;
            c.evictPos   = 0;
            for (CalPoint& p : c.table) p = {0.0f, 0.0f};
        }
    }
    _workingFactor = 0.0f;
}

// ─── Runtime correction ──────────────────────────────────────────────────────

Vec3 AccelCalibrationManager::apply(uint8_t sensor, const Vec3& raw) const {
    uint8_t s = sensor & 1;
    return { applyAxis(_cal[X][s], raw.x),
             applyAxis(_cal[Y][s], raw.y),
             applyAxis(_cal[Z][s], raw.z) };
}

// ─── Calibration session ─────────────────────────────────────────────────────

void AccelCalibrationManager::captureZero(uint8_t sensor, const Vec3& mean) {
    uint8_t s = sensor & 1;
    _cal[X][s].zeroOffset = mean.x;
    _cal[Y][s].zeroOffset = mean.y;
    _cal[Z][s].zeroOffset = mean.z;
    Serial.printf("[AccelCal] zero S%u: x=%+.4f g  y=%+.4f g  z=%+.4f g\n",
                  s, mean.x, mean.y, mean.z);
}

void AccelCalibrationManager::commitPoint(const Vec3& raw1, const Vec3& raw2) {
    // Subtract each table's zero offset before storing so the table is indexed
    // in the same DC-corrected space that apply() uses. Take absolute value
    // since the gain correction is symmetric (same nonlinearity at ±G).
    const Vec3* raw[2] = {&raw1, &raw2};
    for (uint8_t s = 0; s < 2; s++) {
        const float axisRaw[3] = {raw[s]->x, raw[s]->y, raw[s]->z};
        for (uint8_t a = 0; a < 3; a++) {
            AxisCal& c = _cal[a][s];
            sortedInsert(c, fabsf(axisRaw[a] - c.zeroOffset), _workingFactor);
        }
    }

    Serial.printf("[AccelCal] Committed factor=%+.4f\n", _workingFactor);
    printTable();
}

void AccelCalibrationManager::clearAllTables() {
    for (auto& axis : _cal) {
        for (AxisCal& c : axis) {
            c.len      = 0;
            c.evictPos = 0;
        }
    }
    Serial.println("[AccelCal] All correction tables cleared (zero offsets preserved).");
}

// ─── Diagnostics ─────────────────────────────────────────────────────────────

void AccelCalibrationManager::printTable() const {
    for (uint8_t s = 0; s < 2; s++) {
        for (uint8_t a = 0; a < 3; a++) {
            const AxisCal& c = _cal[a][s];
            Serial.printf("  [S%u %c | zero=%+.3fg | %u/%u pts]",
                          s, AXIS_NAMES[a], c.zeroOffset, c.len, ACCEL_CAL_POINTS);
            for (uint8_t i = 0; i < c.len; i++)
                Serial.printf("  %.1fG→%+.4f", c.table[i].g, c.table[i].factor);
            Serial.println();
        }
    }
}
