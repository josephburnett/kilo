#include "board_main.h"
#include "../../../body/src/core/body.h"
#include "../../../body/src/core/link.h"  // g_body
#include "../../../body/test/virtual_board.h"

namespace {
bool works = true;
int start_ticks = 0;
int starting = 0;  // ticks of its start behind it

// background()'s: a failed sensor's start takes its upload, and out of LIMP it begins from scratch; from there he goes on by
// the board's own code.
void restart_sensor() {
  starting = works && g_body.imu_fault && body_mode(g_body) == KILO_MODE_LIMP ? starting + 1 : 0;
  if (starting <= start_ticks) return;
  starting = 0;
  body_imu_recovered(g_body);
}
}  // namespace

extern "C" {
void vb_sensor(int status, int ticks) {
  works = status == IMU_FRESH;
  start_ticks = ticks;
  vb_imu(status);
}

void vb_main(void) {
  restart_sensor();
  vb_tick();
}
}
