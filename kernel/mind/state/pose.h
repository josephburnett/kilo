// pose: what the mind last commanded of the joints (Kilo::now.sent), whoever sent it (a trick, the alive layer's
// small moves, a walk, the self-measurement): the last POSE key (the joints or feet it commands, the attitude the
// model expects there and what the model has him stand on, its support bits), how far the planted feet have pushed
// him ahead, and where the head is. What the body reports back is the last reading (state/reading.h). The Mind
// writes it (the link's frame tap, and every reading); it adds nothing to the recording: every frame it is made of
// is recorded.
//
// The head is the one belief of where the board has pan, tilt and tail (a servo follows as late as [model] says:
// the reader asks for the tick that long before). It is not only what was commanded last: the board gives each of the
// three to the stream whose keys drive it, else to a SET_HEAD hold, at that hold's speed and at once, whatever keys
// are queued, else to the posture IDLE holds; it fades from one to the next (body/src/core/arbiter.cpp), and its balance in
// joint space leans the head too, but not a held one ([balance] joint_gain). So it is carried on a tick at a time by
// those rules, and the readings say how much the board corrects, when a hold or a stream is over by itself (another
// epoch) and when a reflex has the joints. JOINTS holds it to what the board puts out (cross/checks.h).
#ifndef KILO_MIND_STATE_POSE_H
#define KILO_MIND_STATE_POSE_H
#include <stdint.h>
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"
#include "state/reading.h"

namespace kilo {
namespace state {

struct Sent {
  explicit Sent(const ModelNumbers& n = ModelNumbers());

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

 private:
  static constexpr int kWays = 32;  // the keys the board queues, the servos' dead time, and room
  Way ways_[kWays];
  int n_ = 0;
  Way begin(uint16_t tick);  // where a key arriving after that tick starts from
  void add(const Way& w);

  // The head as the board has it after a tick of its own. In 1/16 deg.
  enum class Owner : uint8_t { None, Idle, Hold, Stream, Reflex };
  struct Joint {
    Owner owner = Owner::None;
    double out = 0;             // put out last
    bool off = true;            // ... and nothing is now
    bool sure = false;          // it got where it was sent since it was last not known ...
    bool ever = false;          // ... or at any time
    double from = 0;            // the posture's move: from here ...
    bool from_off = false;      // ... or from limp: nobody knows where, and only the slew paces it
    double fade = 0;            // a hand-over: from here ...
    int fade_i = 0, fade_n = 0;  // ... so far along
    double cur = 0;             // the stream's own
    bool cur_any = false;
  };
  struct Head {
    uint16_t tick = 0;
    Joint j[kHead];
    uint8_t posture = KILO_POSTURE_LIMP;  // IDLE's
    int move_i = 0, move_n = 0;           // its move
    int16_t hold[kHead] = {KILO_HEAD_NOT_HELD, KILO_HEAD_NOT_HELD, KILO_HEAD_NOT_HELD};
    double hold_step = 0;
    int hold_left = 0;  // ticks until a hold nobody refreshes is let go
    bool stream = false, stream_feet = false, reflex = false;
    double lean[kHead] = {};  // what the board's balance adds to a joint nobody holds, by the last reading
  } head_;
  bool began_ = false;
  uint8_t epoch_ = 0;
  uint16_t asked_ = 0;        // the tick the last SET_POSTURE came in
  uint16_t reflex_tick_ = 0;  // the last in which a reflex had him
  static constexpr int kKept = 128;  // ticks: the servos' lag, a picture's way to the check
  struct Was {
    uint16_t tick = 0;
    uint8_t given = 0;
    int16_t a[kHead] = {};
  } was_[kKept];
  int slew_, fade_ticks_, move_ticks_;
  ModelNumbers::Balance balance_;

  void idle(uint8_t posture, int ticks, bool again);
  void step(Head* h) const;  // one tick on
  void to(uint16_t tick);    // head_ carried on, each tick kept
  static Was say(const Head& h);
  void leans(const kilo_telemetry_t& t);
};

}  // namespace state
}  // namespace kilo

#endif
