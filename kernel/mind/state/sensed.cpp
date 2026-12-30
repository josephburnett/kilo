#include "state/sensed.h"
#include "cross/checks.h"
#include "link/consts.h"
#include "state/kilo.h"
#include "state/view.h"
#include "util/dmath.h"

namespace kilo {
namespace state {

FloorEcho floor_seen(const Body& body, const Reading& r, const Sent& sent, const Beam& beam) {
  if (beam.down <= body.numbers.model.sensor.ultrasonic_floor_tilt_deg) return FloorEcho();  // (it does not look at the floor)
  const PitchRoll<int32_t> at = attitude_of(r.t);
  Where w;  // (level while his attitude is not known)
  if (r.settled) body_attitude(body, from_a16((double)at.pitch), from_a16((double)at.roll), &w);
  return floor_echo(body, beam.down, beam.rise + cross::height_at(body, sent, r, r.t.tick, w.pitch, w.roll));
}

void state_estimate(const Body& body, const Reading& r, const Prior& prior, const Sent& sent, Sensed* s) {
  const kilo_telemetry_t& t = r.t;
  const PitchRoll<int32_t> at = attitude_of(t);
  const int16_t pitch = (int16_t)at.pitch, roll = (int16_t)at.roll;
  s->still.on_telemetry(r.at_us, t, r.settled);

  // his own motion as the servos show it now: the commands of their dead time ago
  const Sent::Own own = sent.at((uint16_t)(t.tick - (uint16_t)body.lag_ticks(KILO_TICK_MS)));
  // which way the beam goes: where the neck has the head (state/view.h), on the body as it is tipped (level, while that is not known)
  // (level, while that is not known: what the sensor reads level)
  const Beam beam = beam_of(body, r.settled ? from_a16((double)pitch) : (double)body.imu_pitch_deg, r.settled ? from_a16((double)roll) : (double)body.imu_roll_deg, {own.pan(), own.tilt()});
  const FloorEcho floor = prior.lying ? FloorEcho() : floor_seen(body, r, sent, beam);
  // His head is as near the floor as lying has it (the beam's near rim meets the floor nearer than the sensor ever read
  // it lying, [loops.posture] floor_min_mm): on his way down, or in a trick. So near, what the sensor reads is the floor,
  // once or twice over (the sound goes between his head and the floor), and no rule of the beam says which: every
  // reading is the floor's, as when he lies.
  const bool at_floor = floor.looks() && floor.rim < body.numbers.loops.posture.floor_min_mm;
  s->floor_mm = prior.lying || at_floor ? -1 : floor.from;
  s->range.feed((double)r.at_us / 1e6, t, s->floor_mm, (double)prior.ahead_mm / 16, floor.far);
  if (!r.settled) s->approach = perception::Approach(body.numbers);  // (which way the beam points is not known)
  else s->approach.feed((double)r.at_us / 1e6, s->range, from_a16((double)t.rate_yaw), beam.left, beam.down, own.ahead_mm);

  const bool was_down = s->down();
  s->reflex = t.mode == KILO_MODE_FALLEN;
  s->board_rest = t.mode == KILO_MODE_IDLE && !servos_off(t) && !streams(t) && t.support == 0;
  s->board_says = {};
  if (t.flags & KILO_TELEMETRY_FLAGS_DOWN) {
    s->board_says.down = true;
    s->board_says.would = t.mode == KILO_MODE_LOW_BATT || t.mode == KILO_MODE_LINK_LOST;
    s->board_says.mode = t.mode;
    if (r.settled) s->estimator.attitude_class(pitch, roll, &s->board_says.lies);
  }
  const intent::State before = s->is();
  const bool first = !s->estimator.started();
  // (which way up he is is not known before the attitude has settled: until then he has not come to rest)
  if (s->estimator.feed({r.at_us, pitch, roll, r.settled ? s->still.for_us(perception::Still::Rest, r.at_us) : 0, t.mode,
                         (intent::Cmd)prior.asked}) ||
      first)
    s->turn = {before, s->estimator.estimate().confidence, pitch, roll};
  s->laid = s->board_says.would || (s->laid && s->is() == intent::State::Moving);
  // (as the reflex has him the estimate still says how he stood)
  if (!s->down()) s->fell = s->fell && !s->upright();
  else if (!was_down && !servos_off(t) && t.mode != KILO_MODE_CALIB) s->fell = true;
}

kilo_rec_still_t still_record(const Reading& r, const Sensed& s) {
  using perception::Still;
  static_assert(KILO_STILL_FLAGS_REST == 1u << (int)Still::Rest && KILO_STILL_FLAGS_ROLL == 1u << (int)Still::Roll &&
                    KILO_STILL_FLAGS_FLOOR == 1u << (int)Still::Floor && KILO_STILL_FLAGS_LEVEL == 1u << (int)Still::Level &&
                    KILO_STILL_FLAGS_HELD == 1u << (int)Still::Held && (int)Still::kCount == 5,
                "still_flags are Still's bounds");
  kilo_rec_still_t o = {r.t.tick, 0};
  for (int i = 0; i < (int)Still::kCount; i++)
    if (s.still.still((Still)i)) o.still = (uint8_t)(o.still | 1u << i);
  return o;
}

kilo_rec_range_t range_record(const Reading& r, const Sensed& s) {
  const perception::Range& a = s.range;
  kilo_rec_range_t o = {};
  o.tick = r.t.tick;
  o.range_mm = a.has() ? (uint16_t)d_iround(a.mm()) : (uint16_t)0;
  o.seen = (uint8_t)a.last();
  o.ahead = (uint8_t)a.ahead();
  o.stand = (uint8_t)a.stand();
  o.flags = (uint8_t)((a.clear() ? KILO_RANGE_FLAGS_CLEAR : 0) | (a.close_hold() ? KILO_RANGE_FLAGS_CLOSE_HOLD : 0));
  return o;
}

kilo_rec_approach_t approach_record(const Reading& r, const Sensed& s) {
  const perception::Approach& a = s.approach;
  kilo_rec_approach_t o = {};
  o.tick = r.t.tick;
  o.state = a.state();
  o.range_mm = s.range.has() ? (uint16_t)d_iround(s.range.mm()) : (uint16_t)0;
  o.closing_mm_s = (int16_t)d_iround(d_max(-32000, d_min(32000, a.closing_mm_s())));
  o.own_mm_s = (int16_t)d_iround(d_min(32000, a.own_mm_s()));
  o.sweep = (int16_t)d_iround(d_min(32000, a.sweep_deg() * 16));
  o.hourly = a.hourly();
  return o;
}

kilo_rec_posture_error_t posture_error_record(const Reading& r, const Sensed& s) {
  const intent::Residual& e = s.estimator.residual();
  return {r.t.tick, (uint8_t)e.against, (uint8_t)(e.has_pitch ? 1 : 0), e.err_pitch, e.err_roll};
}

kilo_rec_board_down_t board_down_record(const Reading& r, const Sensed& s) {
  const Sensed::Said& b = s.board_says;
  return {r.t.tick, (uint8_t)b.down, b.mode, (uint8_t)b.lies, (uint8_t)s.down(), (uint8_t)b.would};
}

bool moved(const kilo_rec_posture_error_t& a, const kilo_rec_posture_error_t& said, double step_deg) {
  return a.against != said.against || d_fabs(from_a16((double)a.err_pitch - said.err_pitch)) >= step_deg ||
         d_fabs(from_a16((double)a.err_roll - said.err_roll)) >= step_deg;
}

bool Sensed::down() const {
  if (reflex || laid) return true;
  return intent::fallen(is()) || (is() == intent::State::Moving && intent::fallen(estimator.resting()));
}

bool Sensed::upright() const { return intent::upright(is()); }

uint8_t Sensed::where() const {
  switch (is()) {
    case intent::State::Standing: return KILO_POSTURE_STAND;
    case intent::State::Sitting: return KILO_POSTURE_SIT;
    case intent::State::Resting: return KILO_POSTURE_REST;
    default: return 0;
  }
}

const char* Sensed::down_words() const {
  if (!down()) return nullptr;
  switch (is()) {
    case intent::State::OnBack: return "he is on his back";
    case intent::State::OnLeftSide: return "he lies on his left side";
    case intent::State::OnRightSide: return "he lies on his right side";
    case intent::State::OnEnd: return "he is on his end (nose or tail down)";
    default: return reflex ? "his fall reflex holds him" : laid ? "he fell as his board laid him down" : "he is moving after a fall";
  }
}

}  // namespace state
}  // namespace kilo
