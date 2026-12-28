// board_replay: a recording through the board's own code (core/, as it runs on Kilo): what it was sent and what it
// read, a tick at a time, and what it then reports held against what he recorded. The prediction is the code's, the
// reading is TELEMETRY's (JOINTS', EVENT's), and what is left over says where the two are not the same board.
//
// What goes in: every frame the mind sent, at the tick the board had it (TELEMETRY last_rx_seq says by which tick, the
// time it went out says which of the ticks between two readings); the attitude and the rates of each TELEMETRY (of a
// tick between two of them: the attitude on the straight line, the rates IMU_RAW's where there is one); the converter's counts (BATTERY_RAW; in a recording without them the
// pack is not replayed). What the board was before the first of it is not recorded, so it begins at a reading that says
// it all: limp, or a posture held with nothing else on, whose joints a JOINTS gives; and begins again there when it
// has lost him.
//
// Its calls are the library's: virtual_board.h (vb_replay_*).
#ifndef KILO_TEST_BOARD_REPLAY_H
#define KILO_TEST_BOARD_REPLAY_H
#include "../src/core/body.h"

// One tick of main.cpp's (virtual_board.cpp): `between` hands the board what came during it, after body_tick.
void board_tick(const TickIn& in, void (*between)(void));
// main.cpp's boot (virtual_board.cpp): warm: with the outputs it has.
void board_boot(bool warm, uint8_t cause, uint8_t epoch, uint16_t last_alive, bool imu_ok);

#endif
