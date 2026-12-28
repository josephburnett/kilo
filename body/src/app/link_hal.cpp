// The hardware side of core/link: UART rings, PCA9685 read-back, MPU
// offsets, reboot, and the STATS / TELEMETRY values the app measures.
#include "../core/link.h"
#include "../features.h"
#include "../hal/eyes.h"
#include "../hal/ultrasonic.h"
#include "../hal/clock.h"
#include "../hal/i2c.h"
#include "../hal/mpu6050.h"
#include "../hal/pca9685.h"
#include "../hal/sys.h"
#include "../hal/uart.h"
#include "main.h"

bool link_hal_read(uint8_t* c) { return uart_read(c); }
uint8_t link_hal_tx_free(void) { return uart_tx_free(); }
uint16_t link_hal_us(void) { return (uint16_t)clock_micros(); }
void link_hal_write(const uint8_t* data, uint8_t len) { uart_write(data, len, 0); }

void link_hal_sample(LinkSample* s) {
  s->dist_mm = g_stats.dist_mm;
  s->dist_fresh = g_stats.dist_fresh;
  g_stats.dist_fresh = 0;
  uint16_t us = g_stats.tick_us_window;
  g_stats.tick_us_window = 0;
  s->tick_load = (uint8_t)(us >= 25500 ? 255 : (us + 99) / 100);
  s->overrun = g_stats.overruns != g_stats.overruns_seen;
  g_stats.overruns_seen = g_stats.overruns;
}

void link_hal_stats(kilo_stats_t* s) {
  UartStats u;
  uart_stats(&u);
  s->overruns = g_stats.overruns;
  s->max_tick_us = g_stats.max_tick_us;
  s->stack_free_min = sys_stack_free_min();
  s->rx_overflow = u.rx_overflow;
  s->i2c_err = i2c_error_count();
}

uint16_t link_hal_imu_packets(void) { return mpu_packet_count(); }

static void counts_of(const uint8_t* be, kilo_imu_sample_t* s) {
  uint8_t* to = (uint8_t*)s;
  for (uint8_t i = 0; i < DMP_RAW_SIZE; i++) to[i ^ 1] = be[i];  // (big-endian there, little-endian here and on the wire)
}

void link_hal_imu_raw(kilo_imu_raw_t* m) {
  static_assert(sizeof(kilo_imu_sample_t) == DMP_RAW_SIZE, "the packet's raw sample");
  const uint8_t* p = mpu_older(&m->taken);
  m->n = m->taken > KILO_IMU_SAMPLES_MAX ? (uint8_t)KILO_IMU_SAMPLES_MAX : m->taken;
  for (uint8_t i = 0; i < m->n; i++) counts_of(i + 1 < m->n ? p + i * DMP_RAW_SIZE : g_pkt + DMP_RAW_AT, &m->samples[i]);
}

void link_hal_eyes(const uint8_t* p) {
#if KILO_EYES
  if (KILO_ULTRASONIC && us_busy()) return;  // never while an echo is timed: the next refresh shows it
  eyes_show(p[0], p[1], p[2], p[3]);
#else
  (void)p;
#endif
}
