# Unused code

Code that isn't part of the current accelerometer-only build. PlatformIO only
compiles `src/` and `lib/`, so nothing in here is built.

| File | What it is |
|---|---|
| `src/IR.cpp`, `include/IR.h` | IR beacon tracker and sweep |
| `src/IRArena.cpp`, `include/IRArena.h` | Beacon-free IR arena tracker |
| `src/IRTest.cpp` | IR calibration / diagnostics sketch |
| `src/ToFArena.cpp`, `include/ToFArena.h` | TFMini-S time-of-flight arena tracker |
| `src/Magnetometer.cpp`, `include/Magnetometer.h` | MMC5983MA magnetometer spin tracker |

To bring something back: move its `.cpp` into `src/` and its `.h` into
`include/`, then uncomment the matching `ACCEL-ONLY` blocks
(search the code for `ACCEL-ONLY`).
