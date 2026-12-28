// What the board's main loop does for a motion sensor that has failed (body/src/app/main.cpp background()), for the board on
// the laptop, whose core is body/test/virtual_board.h: the loop itself is hardware. Once he is limp the sensor is started
// again, which takes its upload; it goes on from there by the board's own code. Out of LIMP that begins from scratch.
#include "../../../body/src/core/body.h"
#include "../../../body/src/core/link.h"  // g_body

// A tick of it. works: the sensor answers; upload_ticks: how long it takes to start.
extern "C" void vb_sensor_background(int works, int upload_ticks) {
  static int starting = 0;
  starting = works && g_body.imu_fault && body_mode(g_body) == KILO_MODE_LIMP ? starting + 1 : 0;
  if (starting <= upload_ticks) return;
  starting = 0;
  body_imu_recovered(g_body);
}
