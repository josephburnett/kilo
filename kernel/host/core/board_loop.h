// board_loop: the board's own code (body/test/virtual_board.h, a library of its own) in the loop with the dynamics
// (mind/sim/dynamics.h), given the keys of a play as the mind sends them. The simulator is this: the keys in, the board
// balancing on what its motion sensor reads, the body answering the joints it sends. Over a recording it is given the
// keys, and when they were sent, as he recorded them.
//
// Not in it: the link's timing, but for when a recorded key was sent; the player's watch; the sensor's lag and noise.
#ifndef KILO_HOST_CORE_BOARD_LOOP_H
#define KILO_HOST_CORE_BOARD_LOOP_H
#include <stdint.h>
#include <vector>
#include "../../../body/test/virtual_board.h"
#include "board_main.h"
#include "core.h"
#include "planner/model.h"

namespace kilo {
namespace sim {

class BoardLoop {
 public:
  // library: dlopen's handle. The board stands in the posture when this returns; its next tick is the play's first.
  BoardLoop(void* library, uint8_t posture, int kp_q8);
  void keys(const kcd_key* k, int n) { keys_.insert(keys_.end(), k, k + n); }
  // The play's tick k. reads: TELEMETRY's pitch, roll and their rates (degrees); null: as before.
  const kcd_board_says& tick(int k, const planner::real* reads);
  void correct(int roll, int pitch) { correct_(roll, pitch); }
  const vb_state& now() const { return now_; }
  const std::vector<kcd_board_says>& log() const { return log_; }
  // sim/dynamics.h BoardTick; ctx: a BoardLoop.
  static void in_play(void* ctx, int k, const planner::real imu[4], planner::real joints[], int* on_tripod);

 private:
  void send(uint8_t type, const void* payload, uint8_t n);
  void step();

  decltype(&vb_attitude) attitude_;
  decltype(&vb_correct) correct_;
  decltype(&vb_receive) receive_;
  decltype(&vb_main) tick_;
  decltype(&vb_take) take_;
  decltype(&vb_says) says_;
  uint8_t seq_ = 0;
  int32_t first_ = 0;  // the board's tick at the play's first
  vb_state now_ = {};
  size_t sent_ = 0;
  std::vector<kcd_key> keys_;
  std::vector<kcd_board_says> log_;
};

}  // namespace sim
}  // namespace kilo
#endif
