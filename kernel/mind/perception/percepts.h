// percepts: what he feels and sees, the judge at the end of the loop of touch (touch.h) and of the range: a stage run on
// every TELEMETRY (protocol/streams.toml percepts). Its events are recorded (PERCEPT) and it keeps what is so now for the
// behaviour. The numbers: spec [loops.percepts]; near, clear and approaching are the range's and the approach's own.
//
//   near, clear   the range's near and clear begin (the first zone after the start is silent unless it is near)
//   approaching   something comes at him (approach.h), at most once per approach_cooldown_s
//   tilted, level the tilt over tilt_deg for tilt_confirm_s, until under tilt_exit_deg as long; also while he moves himself
//   picked up     the attitude went over pickup_deg in the window (pickup_unpowered_deg with the servos off) for
//                 pickup_confirm_s and a fall is not why (TouchExpected::fall); put down once he is calm for put_down_calm_s near where he rested
//   tap           a jolt on a quiet body, up within tap_rise_s and gone within tap_max_s
//   pet           he is rocked gently to and fro
//   startle       a jolt of startle_deg out of calm within startle_rise_s, or a turn of startle_rate_dps
// tap() and startle() read true for event_hold_s after their event. All but the first three are judged only where the
// expected says so (TouchExpected::judged; picked up: judged_body, so also while a look of his own moves his head).
#ifndef KILO_MIND_PERCEPTION_PERCEPTS_H
#define KILO_MIND_PERCEPTION_PERCEPTS_H
#include <stdint.h>
#include "perception/events.h"
#include "perception/touch.h"
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace perception {

class Percepts {
 public:
  static constexpr int kRecent = 16;

  bool has_t() const { return has_t_; }
  double t() const { return t_; }  // the last reading's, s
  bool near() const { return near_; }
  bool approaching() const { return approaching_; }
  bool clear() const { return clear_; }
  bool tilted() const { return tilted_; }
  TiltDirection tilt_direction() const { return tilt_dir_; }
  bool picked_up() const { return picked_up_; }
  uint32_t put_downs() const { return put_downs_; }  // since the start
  bool pet() const { return has_pet_ && t_ - pet_seen_ <= pet_hold_s_; }
  bool tap() const { return recent(Percept::Tap); }
  bool startle() const { return recent(Percept::Startle); }
  // The events of the last reading.
  const PerceptEvents& events() const { return new_; }
  kilo_rec_percept_t record(int i, uint16_t tick) const { return {tick, (uint8_t)new_.e[i].kind, (uint8_t)new_.e[i].direction}; }
  // When the last event of a kind came (false: never).
  bool last_event_time(Percept p, double* t) const;
  // The last kRecent events, oldest first: i in 0..recent_count().
  int recent_count() const { return recent_n_; }
  const PerceptEvent& recent_event(int i) const { return recent_[(recent_head_ + i) % kRecent]; }
  uint32_t event_total() const { return event_total_; }

 private:
  using Numbers = ModelNumbers::Loops::Percepts;
  friend void percepts(const state::Body&, const state::Reading&, const state::Sensed&, const TouchExpected&, const TouchResidual&, Percepts*);
  bool recent(Percept p) const { return has_last_[(int)p] && t_ - last_[(int)p] <= event_hold_s_; }
  bool may(Percept p, double cooldown) const { return !has_last_[(int)p] || t_ - last_[(int)p] >= cooldown; }
  PerceptEvent& add(Percept p);
  void ranges(const state::Sensed& s);
  void tilt(const Numbers& n, const state::Reading& r, const TouchResidual& o);
  void pickup(const Numbers& n, const state::Reading& r, const state::Sensed& s, const TouchExpected& e, const TouchResidual& o);
  void jolt(const Numbers& n, const TouchExpected& e, const TouchResidual& o);
  void rocked(const Numbers& n, const TouchExpected& e, const TouchResidual& o);

  bool has_t_ = false;
  double t_ = 0, event_hold_s_ = 0, pet_hold_s_ = 0;
  PerceptEvents new_;
  bool has_last_[(int)Percept::Count] = {};
  double last_[(int)Percept::Count] = {};
  PerceptEvent recent_[kRecent];
  int recent_head_ = 0, recent_n_ = 0;
  uint32_t event_total_ = 0;

  bool range_known_ = false;  // something has been seen, or nothing for long enough to say so
  bool near_ = false, clear_ = false, approaching_ = false;
  bool tilted_ = false, has_tilt_since_ = false;
  TiltDirection tilt_dir_ = TiltDirection::None;
  double tilt_since_ = 0;
  bool picked_up_ = false, has_pick_since_ = false;
  double pick_since_ = 0;
  uint32_t put_downs_ = 0;
  enum class Tap : uint8_t { Idle, Cand, Busy } tap_state_ = Tap::Idle;
  double tap_from_ = 0, tap_peak_ = 0;
  bool has_pet_ = false;
  double pet_seen_ = 0;
};
void percepts(const state::Body& body, const state::Reading& reading, const state::Sensed& sensed, const TouchExpected& expected, const TouchResidual& residual,
              Percepts* out);

}  // namespace perception
}  // namespace kilo

#endif
