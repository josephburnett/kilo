// The board's real core (core/ and core/link.cpp) as a library the laptop loads: Kilo's board, standing still or in
// the simulator's loop (kernel/host/Makefile libkiloboard.so; mind/kilo/vbody/core.py types its calls from this
// header).
//
// It runs what app/main.cpp runs, minus the hardware: a tick is run_tick() (link_poll, body_tick, link_poll, the PCA
// write, link_tick) with the IMU, the battery and the IMU's health as they were last set, then a slice of
// background() (the EEPROM writer, EVENT EEPROM_SAVED). Nothing in core/ is changed for it: the link_hal_* seam is
// the host fake (fake_link_hal.cpp) and the EEPROM is fake_eeprom.cpp. The firmware's state is one board's: a second
// board is a second copy of the library.
#ifndef KILO_TEST_VIRTUAL_BOARD_H
#define KILO_TEST_VIRTUAL_BOARD_H
#include <stdint.h>

// What the mind cannot see directly. Per-joint lists in canonical order (pan, tilt, tail, shoulders LF RF RB LB,
// knees LF RF RB LB); out: a16, -32768 limp. balance_corr: roll, pitch (a16). pose: pitch, roll, dh, xs.
struct vb_state {
  int32_t tick, epoch, mode, posture, idle_moving, holder, reflex, reflex_posture, owner[11], out[11], head_ttl;
  int32_t wd_armed, wd_stage, wd_since, wd_limp_timer;
  int32_t stream_state, pose_queued, stream_support, stream_flags, pose_dropped, pose_underruns, pose[4], limited;
  int32_t fall_state, fall_axis, fall_timer, balance_req, balance_enable, balance_active, balance_corr[2];
  int32_t batt_level, batt_mv, no_battery, imu_fault, cfg_state, cfg_busy, events_queued;
};
// One BATTERY_RAW: the board's tick, the ADC's counts of the pack and of the bandgap (0: not sampled yet), and what
// the board makes of them (core/battery.h): the pack scaled for the supply, and that filtered (TELEMETRY batt_mv).
// settled: five of the filter's time constants of samples without a gap behind it, so what the board's filter held
// before the first sample no longer shows.
struct vb_battery_sample {
  int32_t tick, counts, bandgap, mv, filtered_mv, settled;
};
// One TELEMETRY's reading, in a recording without BATTERY_RAW: the board's tick, batt_mv, and the pack before the
// filter as the step since the last reading gives it (its mean over the samples between them; -1: no sample
// between them).
struct vb_battery_reading {
  int32_t tick, filtered_mv, mv;
};
// The gains of a SET_BALANCE as they act on one axis, and a reading of that axis (a16, a16/s): ticks since the
// reading before, and the correction (the first's is where the replay starts).
struct vb_law {
  int32_t active, kp_q8, kd_ms, deadband_deg, max_deg;
};
struct vb_law_reading {
  int32_t ticks, measured, ref, rate, corr;
};

extern "C" {
// Power on: epoch 0 (a real one starts at a random epoch), limp, HELLO(cause, the firmware's build), EVENT BOOT and
// what the config's state (core/config.h ConfigState) and the IMU's bring; level, 8.1 V.
void vb_cold(int config_state, int imu_ok, int cause, uint32_t fw_build);
// A reset with the PCA9685 still driving: the outputs held, the epoch the last one's successor, HELLO(cause). A
// REBOOT the board acked does this too, as the AVR's watchdog.
void vb_warm(int cause);
void vb_attitude(int pitch, int roll, int rate_pitch, int rate_roll, int rate_yaw);  // the IMU's from now on (a16)
void vb_imu(int status);      // core/body.h ImuStatus from now on
void vb_battery(int counts);  // the pack's ADC counts, sampled as main.cpp does (< 0: no samples)
void vb_supply(int counts);   // ...the bandgap's
// The balance's corrections (a16) are these from the next tick on, whatever the IMU says: a recording's, so that
// its poses come out as the joints they were.
void vb_correct(int roll, int pitch);
void vb_receive(const uint8_t* wire, int n);  // bytes from the mind
void vb_tick(void);
// What the board wrote since the last call, at most `room` bytes; *boot_at: where in it a boot began (-1: none).
int vb_take(uint8_t* wire, int room, int* boot_at);
void vb_says(vb_state* out);

// The board's own battery reading (core/battery.cpp) over recorded counts, from a board that has just started.
void vb_battery_replay(vb_battery_sample* samples, int n);
// ...and its filter undone over recorded readings.
void vb_battery_undo(vb_battery_reading* readings, int n);
// Its balance on one axis (core/balance.cpp balance_axis_step) over recorded readings, from the correction the
// first of them has.
void vb_law_replay(const vb_law* law, vb_law_reading* readings, int n);
// Its leg (core/ik.cpp): a foot at x, z (mm, z down) as shoulder and knee a16. 0: out of reach.
int vb_ik(int leg, float x, float z, int* shoulder, int* knee);
}

#endif
