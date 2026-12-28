// board_head: the board's own rules for the head, run beside the board: who has each of pan, tilt and tail (a stream's
// keys, a SET_HEAD hold, the posture IDLE holds), the hand-overs, the moves, the balance's lean, the limits and the slew.
// They are not written again here: board_head.cpp compiles the board's core (body/src/core: whole numbers, no hardware,
// the same source the replay of the board runs on the laptop) into the mind and carries one Body on, a tick at a time.
// What the board is told goes in as it takes it; what only its sensors decide comes from the readings: how much it
// corrects, that a reflex has the joints, another epoch.
//
// Used by state/pose.h Sent, which knows when what was sent arrives.
#ifndef KILO_MIND_STATE_BOARD_HEAD_H
#define KILO_MIND_STATE_BOARD_HEAD_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

class BoardHead {
 public:
  static constexpr int kJoints = 3;  // pan, tilt, tail: the board's first three
  BoardHead();                       // as a board that starts: nothing driven, where an unpowered cat lies
  uint16_t tick() const;
  void at_tick(uint16_t tick);       // its clock is there, and nothing moved meanwhile
  void step();                       // one tick on
  // What the mind sends, as payloads the board accepts.
  void pose(const kilo_pose_t& p);
  void posture(const kilo_set_posture_t& p);
  void head(const kilo_set_head_t& p);
  // What the readings say.
  void corrects(int16_t roll, int16_t pitch);
  void epoch(uint8_t epoch);
  bool reflex() const { return reflex_; }
  void reflex_begins();              // it holds him as he is, then lays him down: when, no reading says
  void reflex_ends(bool posture_kept);  // ... and he lies as REST has him; kept: a posture was asked since
  void limp();
  void not_limp();                   // it holds a posture: one nobody here heard of, if it was limp till now

  bool streams() const;
  int16_t a16(int joint) const;      // put out last, or where it was when it was let go
  bool ever(int joint) const { return (ever_ >> joint & 1) != 0; }  // from where is known, now or once
  bool given(int joint) const;       // it is driven, and has got where it was sent since it was last not known

 private:
  bool there(int joint, const int16_t* stream) const;
  alignas(8) uint8_t body_[576];     // the board's Body (board_head.cpp)
  bool reflex_ = false;
  bool guess_ = false;               // which posture IDLE holds is not known
  bool geo_ = false;                 // the correction goes through the feet: the head has none of it
  uint8_t sure_ = 0, ever_ = 0;
};

}  // namespace state
}  // namespace kilo

#endif
