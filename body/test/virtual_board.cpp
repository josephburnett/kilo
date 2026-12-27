#include "virtual_board.h"
#include <math.h>
#include <string.h>
#include "../src/core/body.h"
#include "../src/core/fx.h"
#include "../src/core/ik.h"
#include "../src/core/link.h"
#include "../src/core/params.h"
#include "../src/core/reset.h"
#include "body_fixture.h"
#include "fake_eeprom.h"
#include "fake_link_hal.h"

static_assert(DRIVEN_COUNT == 11, "vb_state's joints");

namespace {
constexpr int kLevelBattery = 803;            // counts: 8.1 V
Config cfg;
TickIn scripted;  // the IMU inputs of every tick
bool corrected = false;  // vb_correct()
int16_t correction[2];
int batt_counts = kLevelBattery, supply_counts = -1;
uint16_t counts[16];
uint32_t build = 0;  // HELLO.fw_build
size_t taken = 0;   // bytes of g_lh.tx already taken
long boot_at = -1;  // where in g_lh.tx the last boot began

// main.cpp's boot sequence from "config loaded" on.
void boot(bool warm, uint8_t cause, uint8_t epoch, uint16_t last_alive, bool imu_ok) {
  boot_at = (long)g_lh.tx.size();
  int16_t held[DRIVEN_COUNT];
  if (warm) memcpy(held, g_body.arb.out, sizeof held);
  params_load(cfg.img);  // a reset reloads the live params from the stored image
  body_init(g_body, &cfg, warm ? held : nullptr, imu_ok, epoch);
  // The PCA's counts are kept across a warm reset (the chip kept driving); everything else starts over.
  uint16_t pca[16];
  for (int c = 0; c < 16; c++) pca[c] = warm ? g_lh.pca[c] : (uint16_t)PCA_FULL_OFF;
  const std::vector<uint8_t> tx = g_lh.tx;
  g_lh.reset();
  g_lh.tx = tx;  // what it wrote goes on (taken indexes it)
  g_lh.decoded_upto = tx.size();
  memcpy(g_lh.pca, pca, sizeof pca);
  uint16_t caps = KILO_HELLO_CAPS_BUZZER | KILO_HELLO_CAPS_ULTRASONIC | KILO_HELLO_CAPS_IR;
  if (imu_ok) caps |= KILO_HELLO_CAPS_DMP;
  link_init(build, caps);
  link_boot(cause, last_alive);
  events_push(g_body.ev, EV_BOOT, cause, 0, g_body.epoch);
  if (cfg.state == CFG_MIGRATED) events_push(g_body.ev, EV_CONFIG_MIGRATED, 0, 0, g_body.epoch);
  if (cfg.state == CFG_DEFAULTED) events_push(g_body.ev, EV_CONFIG_DEFAULTED, cfg.reason, 0, g_body.epoch);
  if (!imu_ok) events_push(g_body.ev, EV_IMU_FAULT, 0, 0, g_body.epoch);
}

// main.cpp background(): the EEPROM writer, one byte per call. On the AVR a byte takes 3.4 ms and background() runs
// between ticks; the fake EEPROM is busy for 2 ready polls, so 18 calls is about 6 bytes per 20 ms tick.
void background() {
  for (int i = 0; i < 18; i++) config_writer_step(cfg);
  if (cfg.saved) {
    cfg.saved = 0;
    events_push(g_body.ev, EV_EEPROM_SAVED, 0, g_body.tick, g_body.epoch);
  }
}

void reboot_if_asked() {
  if (g_lh.reboots) vb_warm(RESET_REQUESTED);
}
}  // namespace

void vb_cold(int config_state, int imu_ok, int cause, uint32_t fw_build) {
  build = fw_build;
  fixture_config(cfg, (uint8_t)config_state);
  if (config_state == CFG_DEFAULTED) cfg.reason = CFG_REASON_PWM_PIN;
  scripted = TickIn();
  scripted.imu = IMU_FRESH;
  vb_attitude(0, 0, 0, 0, 0);
  corrected = false;
  batt_counts = kLevelBattery;
  supply_counts = -1;
  boot(false, (uint8_t)cause, 0, 0, imu_ok != 0);
}

void vb_warm(int cause) {
  boot(true, (uint8_t)cause, reset_boot_epoch(g_body.epoch), g_body.tick, !g_body.imu_fault);
}

void vb_attitude(int pitch, int roll, int rate_pitch, int rate_roll, int rate_yaw) {
  Attitude& a = scripted.att;
  a.pitch = (int16_t)pitch;
  a.roll = (int16_t)roll;
  a.rate_pitch = (int16_t)rate_pitch;
  a.rate_roll = (int16_t)rate_roll;
  a.rate_yaw = (int16_t)rate_yaw;
  // cos(pitch) cos(roll) in Q14 (negative upside down), as the DMP's gravity vector gives for that tilt
  a.gz = (int16_t)(((int32_t)fx_cos((int16_t)pitch) * fx_cos((int16_t)roll)) >> 14);
}

void vb_imu(int status) { scripted.imu = (decltype(scripted.imu))status; }
void vb_battery(int c) { batt_counts = c; }
void vb_supply(int c) { supply_counts = c; }

void vb_correct(int roll, int pitch) {
  corrected = true;
  correction[BAL_ROLL] = (int16_t)roll;
  correction[BAL_PITCH] = (int16_t)pitch;
}

void vb_receive(const uint8_t* wire, int n) {
  g_lh.feed(std::vector<uint8_t>(wire, wire + n));
  link_poll();
  reboot_if_asked();
}

void vb_tick(void) {
  Body& b = g_body;
  TickIn in = scripted;
  if (b.imu_fault) in.imu = IMU_NONE;  // main.cpp stops reading a faulted IMU
  if (in.imu == IMU_FRESH) {
    g_lh.packets = (uint16_t)(g_lh.packets + 2);  // the DMP runs at 100 Hz
    g_lh.raw[2] = 16384;                          // accel z: 1 g
  }
  // main.cpp's phases of the two conversions
  in.batt_valid = batt_counts >= 0 && b.tick && b.tick % BATT_SAMPLE_TICKS == 0;
  if (in.batt_valid) in.batt_counts = (uint16_t)batt_counts;
  in.bg_valid = supply_counts >= 0 && b.tick % BATT_SAMPLE_TICKS == 3;
  if (in.bg_valid) in.bg_counts = (uint16_t)supply_counts;
  link_poll();
  if (corrected) {  // the loop at rest (no gain) steps from here to the correction asked: its low-pass takes its share
    constexpr int kWhole = 1 << KILO_BALANCE_LOWPASS_SHIFT;
    b.bal.kp_q8 = b.bal.kd_ms = 0;
    b.bal.max_deg = BAL_MAX_DEG_LIMIT;
    for (int a = 0; a < 2; a++) {
      b.bal.ax[a].corr = correction[a];
      b.bal.ax[a].lp = (int16_t)(correction[a] * 16 * kWhole / (kWhole - 1));
    }
  }
  body_tick(b, in, counts);
  link_poll();
  memcpy(g_lh.pca, counts, sizeof counts);  // pca_write_all
  link_tick();
  background();
  reboot_if_asked();
}

int vb_take(uint8_t* wire, int room, int* at) {
  size_t n = g_lh.tx.size() - taken;
  if (n > (size_t)room) n = (size_t)room;
  memcpy(wire, g_lh.tx.data() + taken, n);
  *at = boot_at >= 0 && (size_t)boot_at <= taken + n ? (int)(boot_at - (long)taken) : -1;
  if (*at >= 0) boot_at = -1;
  taken += n;
  if (taken == g_lh.tx.size()) {  // all of it read: the log starts over
    g_lh.tx.clear();
    g_lh.decoded_upto = taken = 0;
  }
  return (int)n;
}

void vb_says(vb_state* o) {
  const Body& b = g_body;
  const Arbiter& a = b.arb;
  const Stream& g = b.stream;
  o->tick = b.tick;
  o->epoch = b.epoch;
  o->mode = body_mode(b);
  o->posture = arbiter_idle_posture(a);
  o->idle_moving = arbiter_idle_moving(a);
  o->holder = b.holder;
  o->reflex = a.reflex_active;
  o->reflex_posture = a.reflex.posture;
  for (int k = 0; k < (int)DRIVEN_COUNT; k++) {
    o->owner[k] = a.owner[k];
    o->out[k] = a.out[k];
  }
  o->head_ttl = a.head_ttl;
  o->wd_armed = b.wd.armed;
  o->wd_stage = b.wd.stage;
  o->wd_since = b.wd.since;
  o->wd_limp_timer = b.wd.limp_timer;
  o->stream_state = g.state;
  o->pose_queued = stream_queued(g);
  o->stream_support = g.support;
  o->stream_flags = g.cur.flags;
  o->pose_dropped = g.dropped;
  o->pose_underruns = g.underruns;
  o->pose[0] = g.pose[0];
  o->pose[1] = g.pose[1];
  o->pose[2] = g.dh;
  o->pose[3] = g.xs;
  o->limited = a.limited;
  o->fall_state = b.fall.state;
  o->fall_axis = b.fall.axis;
  o->fall_timer = b.fall.timer;
  o->balance_req = b.balance_req;
  o->balance_enable = b.bal.enable;
  o->balance_active = b.bal.active;
  o->balance_corr[0] = b.bal.ax[BAL_ROLL].corr;
  o->balance_corr[1] = b.bal.ax[BAL_PITCH].corr;
  o->batt_level = b.batt.level;
  o->batt_mv = battery_mv(b.batt);
  o->no_battery = b.batt.no_battery;
  o->imu_fault = b.imu_fault;
  o->cfg_state = cfg.state;
  o->cfg_busy = config_busy(cfg);
  o->events_queued = b.ev.count;
}

namespace {
constexpr double kKept = 1.0 - 1.0 / (1 << KILO_BOARD_BATTERY_FILTER_SHIFT);  // of the filter's error, a sample
}  // namespace

void vb_battery_replay(vb_battery_sample* s, int n) {
  const int settle = (int)ceil(5.0 / -log(kKept));
  Battery b;
  battery_init(b);
  for (int i = 0, run = 0; i < n; i++) {
    run = i && (uint16_t)(s[i].tick - s[i - 1].tick) == BATT_SAMPLE_TICKS ? run + 1 : 0;
    if (s[i].bandgap > 0) battery_supply(b, (uint16_t)s[i].bandgap);
    const uint16_t mv = battery_counts_to_mv((uint16_t)s[i].counts, KILO_BOARD_BATTERY_MV_PER_64);
    Battery first = b;  // a filter that starts here holds the sample itself
    first.seeded = 0;
    battery_sample(first, mv);
    battery_sample(b, mv);
    s[i].mv = battery_mv(first);
    s[i].filtered_mv = battery_mv(b);
    s[i].settled = run >= settle;
  }
}

void vb_battery_undo(vb_battery_reading* r, int n) {
  for (int i = 0; i < n; i++) {
    int samples = 0;  // the filter's steps from the last reading to this one
    if (i)
      for (uint16_t t = (uint16_t)r[i - 1].tick; t != (uint16_t)r[i].tick;) samples += ++t % BATT_SAMPLE_TICKS == 1;  // (the tick counts up at its end)
    const double was = i ? r[i - 1].filtered_mv : 0;
    r[i].mv = !samples ? -1 : !was ? r[i].filtered_mv  // (the filter starts at its first sample)
                                    : (int)lround(was + (r[i].filtered_mv - was) / (1.0 - pow(kKept, samples)));
  }
}

void vb_law_replay(const vb_law* law, vb_law_reading* r, int n) {
  Balance b;
  balance_init(b);
  b.kd_ms = (uint8_t)law->kd_ms;
  b.db_deg = (uint8_t)law->deadband_deg;
  b.max_deg = (uint8_t)law->max_deg;
  BalAxis s = {0, 0};
  if (n > 0) {
    s.corr = (int16_t)r[0].corr;
    s.lp = (int16_t)(s.corr * 16);
  }
  for (int i = 1; i < n; i++) {
    for (int t = 0; t < r[i].ticks; t++)
      balance_axis_step(b, s, law->active != 0, (int16_t)r[i].measured, (int16_t)r[i].ref, (int16_t)r[i].rate,
                        (int16_t)law->kp_q8);
    r[i].corr = s.corr;
  }
}

int vb_ik(int leg, float x, float z, int* shoulder, int* knee) {
  int16_t sh = 0, kn = 0;
  bool ok = ik_leg((uint8_t)leg, (int16_t)(x * 4), (int16_t)(z * 4), &sh, &kn);
  *shoulder = sh;
  *knee = kn;
  return ok;
}
