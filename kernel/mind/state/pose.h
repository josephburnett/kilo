// pose: what the mind last commanded of the joints (Kilo::now.sent), whoever sent it (a trick, the alive layer's
// small moves, a walk, the self-measurement): the last POSE key (the joints or feet it commands, the attitude the
// model expects there and what the model has him stand on, its support bits), how far the planted feet have pushed
// him ahead, and where the head is. What the body reports back is the last reading (state/reading.h). The Mind
// writes it (the link's frame tap, and every reading); it adds nothing to the recording: every frame it is made of
// is recorded.
//
// The head is the one belief of where the board has pan, tilt and tail (a servo follows as late as [model] says:
// the reader asks for the tick that long before). It is not only what was commanded last: the board gives each of the
// three to who has it, fades from one to the next and leans them with its balance, so it is carried on a tick at a time
// by the board's own code (state/board_head.h), told what was sent when it arrives and what the readings say. JOINTS
// holds it to what the board puts out (cross/checks.h).
#ifndef KILO_MIND_STATE_POSE_H
#define KILO_MIND_STATE_POSE_H
#include <stdint.h>
#include "proto/kilo_protocol.h"
#include "state/board_head.h"
#include "state/reading.h"

namespace kilo {
namespace state {

struct Sent {
  bool has = false;
  uint64_t at_us = 0;
  kilo_pose_t key{};  // legs (a16 joints, or q2 feet: its JOINT_* flags), head, the expected attitude, support
  // Leg joint `k` of the key (canonical 3..10, shoulders then knees; degrees), when that leg is in joint mode.
  bool joint_deg(int k, double* deg) const;
  // The frames it is made of; any other tells it nothing.
  static bool takes(uint8_t type) { return type == KILO_MSG_POSE || type == KILO_MSG_SET_HEAD || type == KILO_MSG_SET_POSTURE; }
  // A frame the link sent; now: the last reading.
  void on_sent(uint64_t at, uint8_t type, const uint8_t* payload, uint8_t len, const Reading& now);
  // Every TELEMETRY.
  void on_reading(const Reading& r);

  // Where the commands have him at a tick.
  static constexpr int kPan = 0, kTilt = 1, kTail = 2, kHead = 3;
  struct Own {
    double head[kHead] = {};  // degrees: + left, nose up. As last put out while nothing drives them; 0 while nobody ever has
    uint8_t given = 0;        // a bit each (1 << kPan ..): the board drives it, and from where is known
    double ahead_mm = 0;      // since the start, by the feet on the ground through both of two keys that give feet
    double pan() const { return head[kPan]; }
    double tilt() const { return head[kTilt]; }
  };
  Own at(uint16_t tick) const;

  // A key, or where a stream began.
  struct Way {
    uint16_t tick = 0;
    double ahead_mm = 0;
    bool legs = false;    // it says where the legs are
    uint8_t flags = 0;    // the key's: which legs are joints (else feet), and whether the way to it is eased
    int16_t head[kHead] = {KILO_HEAD_NOT_HELD, KILO_HEAD_NOT_HELD, KILO_HEAD_NOT_HELD};
    int16_t leg[8] = {};  // as POSE has them
  };
  // The two ways a tick lies between and how far along, 0 to 1; after the newest: that one twice. False: before the oldest.
  bool between(uint16_t tick, const Way** a, const Way** b, double* u) const;
  // The keys from one tick to another have his legs move, as far as they say.
  bool legs_moved(uint16_t from, uint16_t to) const;

 private:
  static constexpr int kWays = 32;  // the keys the board queues, the servos' dead time, and room
  Way ways_[kWays];
  int n_ = 0;
  Way begin(uint16_t tick);  // where a key arriving after that tick starts from
  void add(const Way& w);

  BoardHead head_;    // after the last tick it was carried on to
  BoardHead before_;  // ... and before that tick; the same as head_: something was sent in it
  bool began_ = false;
  uint16_t asked_ = 0;        // the tick the last SET_POSTURE came in
  uint16_t reflex_tick_ = 0;  // the last in which a reflex had him
  static constexpr int kKept = 128;  // ticks: the servos' lag, a picture's way to the check
  struct Was {
    uint16_t tick = 0;
    uint8_t given = 0;
    int16_t a[kHead] = {};
  } was_[kKept];

  void to(uint16_t tick);    // head_ carried on, each tick kept
  static Was say(const BoardHead& h);
  static int tick_of(const BoardHead& h) { return h.tick() % kKept; }
};

}  // namespace state
}  // namespace kilo

#endif
