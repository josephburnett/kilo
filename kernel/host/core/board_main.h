// The board's main loop (body/src/app/main.cpp), for the board on the laptop, whose core is body/test/virtual_board.h: the
// loop itself is hardware. Whoever runs that board, tick by tick, runs it by this.
#ifndef KILO_HOST_CORE_BOARD_MAIN_H
#define KILO_HOST_CORE_BOARD_MAIN_H

extern "C" {
// What a read of the motion sensor gives from now on (vb_imu), and how many ticks it takes to start. Until told, it is
// fresh. One that has failed is read no more: fresh again, it is started again once he is limp.
void vb_sensor(int status, int start_ticks);
// A tick, with what the loop does in the background before it.
void vb_main(void);
}

#endif
