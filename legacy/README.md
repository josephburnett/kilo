# legacy/

Five files from Petoi's original OpenCat firmware for the Nybble
(https://github.com/PetoiCamp/OpenCat, by Rongzhong Li), kept unchanged as
reference data. Only `InstinctNybble.h` is built (into the mind, below). The rest of that firmware
(`OpenCat.ino` and the top-level `src/`) was deleted on 2026-11-20; git
history has it, and its built image.

| File | Read by |
|---|---|
| `InstinctNybble.h` | **built into the mind**: `kernel/mind/engine/skill_table.cpp` includes it, and the engine plays its tricks (`engine/skill.h`, docs/tricks.md); `body/test/test_misc.cpp` (built-in postures), `tools/kilo/tricks/legacy.py` (the trick importer's default source; `tools/tests/test_tricks.py` checks the library is fresh) |
| `imu.h`, `skill.h` | `body/test/test_attitude.cpp` (attitude A/B against the legacy `ypr`) |
| `motion.h` | `body/test/test_balance.cpp` (balance gains and `adjust()`) |
| `mpu6050/MPU6050_6Axis_MotionApps_V6_12.h` | `body/test/test_misc.cpp` (the DMP image, byte for byte) |

Licence: MIT, as OpenCat's (the top-level `LICENSE`, copyright Rongzhong Li).
`imu.h` and the MPU6050 header also carry Jeff Rowberg's MIT notice for the
I2Cdev library; keep the notices in the files.
