#include "tricks/model.h"
#include "link/consts.h"
#include "proto/crc16.h"
#include "util/fmt.h"
#include "util/mem.h"
#include "util/str.h"
#include "planner/fmath.h"

namespace kilo {
namespace tricks {

const uint8_t kCanonical[KILO_JOINT_COUNT] = {0, 1, 2, 8, 9, 10, 11, 12, 13, 14, 15};
const uint8_t kMirror[KILO_JOINT_COUNT] = {0, 1, 2, 4, 3, 6, 5, 8, 7, 10, 9};  // LF<->RF, RB<->LB

namespace {

const int8_t kLimits[16][2] = KILO_JOINT_LIMITS_INIT;
constexpr uint16_t kUnusedMask = 0x00F8;  // slots 3-7 (model.py UNUSED)
constexpr uint16_t kLegMask = 0xFF00;     // slots 8-15: the stream drives every leg joint

}  // namespace

static_assert(sizeof(Keyframe) == 14, "Keyframe: 14 B");

uint16_t trick_crc16(const Trick& t) {
  return kilo_crc16((const uint8_t*)t.frames, (uint16_t)(t.n_frames * sizeof(Keyframe)));
}

namespace {
struct MoveDesign {
  const char* name;
  uint16_t design;
};
constexpr MoveDesign kDesigns[KILO_MOVE_DESIGN_COUNT] = KILO_MOVE_DESIGNS_INIT;
}  // namespace

uint16_t move_design(const char* name) {
  for (const MoveDesign& d : kDesigns)
    if (name != nullptr && str_eq(d.name, name)) return d.design;
  return 0;
}

uint8_t trick_id_for(const Trick& t) {
  // header(0) as packed: trick_id, n_frames, loop_start, loop_end, repeats,
  // joint_mask (LE), flags, end_posture, exp_roll, exp_pitch; [1:] skips the id
  const uint8_t h[10] = {t.n_frames, t.loop_start, t.loop_end, t.repeats, (uint8_t)(t.joint_mask & 0xFF),
                         (uint8_t)(t.joint_mask >> 8), t.flags, t.end_posture, (uint8_t)t.exp_roll,
                         (uint8_t)t.exp_pitch};
  uint16_t crc = KILO_CRC16_INIT;
  for (uint32_t i = 0; i < sizeof h; i++) crc = kilo_crc16_update(crc, h[i]);
  const uint8_t* p = (const uint8_t*)t.frames;
  for (uint32_t i = 0; i < t.n_frames * sizeof(Keyframe); i++) crc = kilo_crc16_update(crc, p[i]);
  return (uint8_t)(crc % 254 + 1);
}

const char* trick_problem(const Trick& t) {
  if (t.n_frames < 1 || t.n_frames > kMaxFrames) return "too many frames (kMaxFrames)";
  if (!(t.loop_start <= t.loop_end && t.loop_end < t.n_frames)) return "loop outside the frames";
  if (t.joint_mask == 0) return "no joint is driven";
  if (t.joint_mask & kUnusedMask) return "an unused joint slot is driven";
  if ((t.joint_mask & kLegMask) != kLegMask) return "a leg joint is not driven (the stream drives every leg)";
  if (t.frames == nullptr) return "no frames";
  uint16_t mask = 0;
  for (uint8_t i = 0; i < t.n_frames; i++) {
    const Keyframe& f = t.frames[i];
    if (f.dur < 1) return "a frame's dur is 0";
    if ((f.flags & kEasingMask) == kEasingReserved) return "easing 3 is reserved";
    for (uint32_t k = 0; k < KILO_JOINT_COUNT; k++) {
      int8_t a = f.ang[k];
      if (a == kAngleUnchanged) {
        if (i == 0 && k >= 3) return "frame 0 leaves a leg joint unchanged (the stream needs every leg's angle)";
        continue;
      }
      uint8_t j = kCanonical[k];
      mask = (uint16_t)(mask | (1u << j));
      if (a < kLimits[j][0] || a > kLimits[j][1]) return "an angle outside its joint's limits";
    }
  }
  if (mask != t.joint_mask) return "joint_mask is not the joints the frames drive";
  if ((t.flags & kTrickFallOk) && t.track_support == nullptr)
    return "a move the predictor does not follow (FALL_OK) says what he stands on in every frame";
  if (t.n_gates > 0) {
    if (t.gates == nullptr || t.n_gates > kMaxGates) return "too many gates";
    if (t.repeats > 1 || t.loop_start != 0 || t.loop_end != 0) return "a trick with gates does not loop";
    for (uint8_t i = 0; i < t.n_gates; i++) {
      const TrickGate& g = t.gates[i];
      if (g.frame + 1 >= t.n_frames) return "a gate after the last frame";
      if (i > 0 && g.frame <= t.gates[i - 1].frame) return "gates out of order";
      if (g.kind != kGateStill && g.kind != kGateRollPast) return "an unknown gate";
      if (g.max_ticks == 0) return "a gate that never opens";
      if (t.frames[g.frame + 1].dur < KILO_POSE_LOOKAHEAD_TICKS) return "the move after a gate is quicker than the look-ahead";
    }
  }
  return nullptr;
}

const char* gate_how_name(uint8_t how) {
  switch (how) {
    case kGateMet:
      return "met";
    case kGateStalled:
      return "stalled";
    case kGateTimedOut:
      return "timed out";
    default:
      return "not reached";
  }
}

int32_t roll_to_go_a16(int16_t roll_a16, bool mirror) {
  // TELEMETRY's roll is the right side up +: rolling over his right side toward upright it goes from
  // -180 (his back) through -90 (on his right side) to 0
  int32_t r = mirror ? -(int32_t)roll_a16 : (int32_t)roll_a16;
  return r <= 0 ? -r : 360 * 16 - r;
}

uint8_t speed_q6(double speed) {
  double x = speed * 64.0;
  if (!(x >= kSpeedMin - 0.5 && x < 255.5)) return 0;
  return (uint8_t)(x + 0.5);
}

uint32_t phase_ticks(uint32_t n, uint8_t speed_q6) {
  if (speed_q6 == 0) speed_q6 = kSpeedUnity;
  return (n * 64u + speed_q6 - 1u) / speed_q6;
}

bool total_ticks(const Trick& t, uint8_t speed_q6, uint32_t* ticks) {
  if (t.repeats == kRepeatForever) return false;
  // player.py play_order(): 0..loop_end, then (plays - 1) x loop_start..loop_end, then the rest
  uint32_t plays = t.repeats > 1 ? t.repeats : 1u;
  uint32_t total = 0;
  for (uint8_t f = 0; f < t.n_frames; f++) {
    uint32_t phase = phase_ticks(t.frames[f].dur, speed_q6) + phase_ticks(t.frames[f].hold, speed_q6);
    total += phase * ((f >= t.loop_start && f <= t.loop_end) ? plays : 1u);
  }
  *ticks = total;
  return true;
}

namespace {
// a16 as "-12.3" (tenths, truncated toward zero)
const char* deg(char* buf, int a16) {
  format_fixed(buf, 12, a16 * 10 / 16, 1);
  return buf;
}
}  // namespace

const char* fmt_a16(char* buf, int a16) { return deg(buf, a16); }

int32_t wrap_a16(int32_t d) {
  while (d > 180 * 16) d -= 360 * 16;
  while (d <= -180 * 16) d += 360 * 16;
  return d;
}

void GuardWatch::reset(const Trick& t, uint8_t speed_q6, const int16_t* pitch, const int16_t* roll,
                       const int16_t* wide, const Knots* knots) {
  t_ = &t;
  pitch_ = pitch;
  roll_ = roll;
  wide_ = wide;
  knots_ = knots != nullptr ? *knots : Knots();
  off_path_ = false;
  have_off_ = false;
  have_worst_ = false;
  worst_ = Worst();
  roll_track_over_ = 0;
  n_ = t.guards != nullptr ? (t.n_guards < kMaxGuards ? t.n_guards : kMaxGuards) : 0;
  over_ = 0;
  fired_ = false;
  why_[0] = 0;
  // when each guarded frame's hold first starts, in play order (player.py play_order; a forever loop once)
  uint32_t plays = t.repeats == kRepeatForever ? 1u : (t.repeats > 1 ? t.repeats : 1u);
  for (uint8_t i = 0; i < n_; i++) {
    sum_[i] = 0;
    count_[i] = 0;
    done_[i] = false;
    have_roll0_[i] = false;
    push_over_[i] = 0;
    uint8_t g = t.guards[i].frame < t.n_frames ? t.guards[i].frame : 0;
    uint32_t acc = 0, h0 = 0, m0 = 0;
    bool found = false;
    auto visit = [&](uint8_t f) {
      if (found) return;
      m0 = acc;
      acc += phase_ticks(t.frames[f].dur, speed_q6);
      if (f == g) {
        h0 = acc;
        found = true;
        return;
      }
      acc += phase_ticks(t.frames[f].hold, speed_q6);
    };
    for (uint8_t f = 0; f <= t.loop_end && f < t.n_frames; f++) visit(f);
    for (uint32_t p = 1; p < plays; p++)
      for (uint8_t f = t.loop_start; f <= t.loop_end; f++) visit(f);
    for (uint32_t f = t.loop_end + 1u; f < t.n_frames; f++) visit((uint8_t)f);
    uint32_t h = phase_ticks(t.frames[g].hold, speed_q6);
    from_us_[i] = ticks_to_us(2u * h0 + h) / 2;  // h0 + h / 2 ticks
    move_us_[i] = ticks_to_us(m0);
    decide_us_[i] = ticks_to_us(h0 + h - (h > kEarlyTicks ? kEarlyTicks : h));
  }
  // the path watch: the frame plays in play order (a loop's repeats unrolled, a loop for ever up to
  // kMaxSegments plays)
  nf_ = 0;
  nseg_ = 0;
  have_start_ = have_pred_ = false;
  track_over_ = pitch_over_ = rate_over_ = 0;
  if (t.track_a16 != nullptr || pitch != nullptr || roll != nullptr) {
    uint32_t acc = 0;
    bool seen[kMaxFrames] = {};
    auto visit = [&](uint8_t f) {
      if (nseg_ >= kMaxSegments) return;
      Segment& s = seg_[nseg_++];
      s.frame = f;
      s.from = ticks_to_us(acc);
      acc += phase_ticks(t.frames[f].dur, speed_q6);
      s.to = ticks_to_us(acc);
      acc += phase_ticks(t.frames[f].hold, speed_q6);
      s.end = ticks_to_us(acc);
      if (!seen[f]) {
        seen[f] = true;
        f_from_[f] = s.from;
      }
    };
    uint32_t plays2 = t.repeats == kRepeatForever ? kMaxSegments : (t.repeats > 1 ? t.repeats : 1u);
    for (uint8_t f = 0; f <= t.loop_end && f < t.n_frames; f++) visit(f);
    for (uint32_t p = 1; p < plays2 && nseg_ < kMaxSegments; p++)
      for (uint8_t f = t.loop_start; f <= t.loop_end; f++) visit(f);
    for (uint32_t f = t.loop_end + 1u; f < t.n_frames; f++) visit((uint8_t)f);
    nf_ = t.n_frames;
  }
}

int16_t GuardWatch::nose_at(uint8_t frame) const {
  if (t_->track_a16 != nullptr) return t_->track_a16[frame];
  return (int16_t)-pitch_[frame];
}

// The model's attitude at t_us (which: 0 the nose up, 1 the roll), from the frame plays: from the one
// before (or the first reading) to this one's along its easing, kTrackLagUs late.
bool GuardWatch::path_at(uint64_t t_us, int which, int16_t* a16, uint8_t* frame) const {
  if (nseg_ == 0 || !have_start_) return false;
  if (which == 0 && t_->track_a16 == nullptr && pitch_ == nullptr) return false;
  if (which == 1 && roll_ == nullptr) return false;
  uint64_t t = t_us > kTrackLagUs ? t_us - kTrackLagUs : 0;
  for (uint8_t i = 0; i < nseg_; i++) {
    const Segment& s = seg_[i];
    if (t >= s.end && i + 1 < nseg_) continue;
    uint8_t f = s.frame;
    int32_t a, b;
    if (which == 0) {
      a = i == 0 ? start_a16_ : nose_at(seg_[i - 1].frame);
      b = nose_at(f);
    } else {
      a = i == 0 ? start_roll_ : roll_[seg_[i - 1].frame];
      b = roll_[f];
    }
    planner::real u = 1;
    if (t < s.to && s.to > s.from) u = t <= s.from ? 0 : (planner::real)(t - s.from) / (planner::real)(s.to - s.from);
    if ((t_->frames[f].flags & kEasingMask) == kCosine) u = ((planner::real)1 - planner::m_cos(planner::kPi * u)) / 2;
    // the move's knot (the predictor's path for the move from the frame before, or from where he started):
    // the line goes through it
    bool knot = knots_.u != nullptr && knots_.u[f] != 0 && (i == 0 || seg_[i - 1].frame + 1 == f) &&
                (which == 1 || t_->track_a16 == nullptr);
    if (knot) {
      planner::real ku = (planner::real)knots_.u[f] / 255;
      int32_t k = which == 0 ? -(int32_t)knots_.pitch[f] : (int32_t)knots_.roll[f];
      if (u <= ku) {
        b = k;
        u = u / ku;
      } else {
        a = k;
        u = (u - ku) / (1 - ku);
      }
    }
    // the shorter way round (lying, the roll and the reflected pitch go through +-180)
    int32_t d = wrap_a16(b - a);
    *a16 = (int16_t)wrap_a16(a + (int32_t)((planner::real)d * u));
    *frame = f;
    return true;
  }
  return false;
}

bool GuardWatch::predicted(uint64_t t_us, int16_t* nose_up_a16, uint8_t* frame) const {
  return path_at(t_us, 0, nose_up_a16, frame);
}

bool GuardWatch::predicted_roll(uint64_t t_us, int16_t* roll_a16) const {
  uint8_t f = 0;
  return path_at(t_us, 1, roll_a16, &f);
}

const char* GuardWatch::feed(uint64_t t_us, int16_t pitch_a16, int16_t roll_a16, int16_t rate_pitch_a16) {
  if (t_ == nullptr || fired_) return nullptr;
  char a[12], b[12], c[12];
  int16_t nose = (int16_t)-pitch_a16;
  if (!have_start_) {
    start_a16_ = nose;
    start_roll_ = roll_a16;
    have_start_ = true;
  }
  if (t_->pitch_max_a16 > 0) {
    pitch_over_ = nose > t_->pitch_max_a16 ? (uint8_t)(pitch_over_ + 1) : (uint8_t)0;
    if (pitch_over_ >= 2) {
      fired_ = true;
      format(why_, sizeof why_, "nose up %s deg past %s", deg(a, nose), deg(b, t_->pitch_max_a16));
      return why_;
    }
  }
  int16_t pred = 0;
  uint8_t fr = 0;
  if (predicted(t_us, &pred, &fr)) {
    last_pred_ = pred;
    last_frame_ = fr;
    have_pred_ = true;
    bool watching = t_us >= f_from_[t_->watch_from < nf_ ? t_->watch_from : nf_ - 1] &&
                    (t_->watch_until == 0 || t_->watch_until >= nf_ || t_us < f_from_[t_->watch_until]);
    // the band: the rear-up's own, or the watch's plus the prediction's widening for this frame
    // (a move with its own path but no band of its own, a skill (engine/skill.h): the watch's)
    bool own = t_->track_a16 != nullptr && t_->track_band_a16 > 0;
    int16_t band = own ? t_->track_band_a16 : (int16_t)(kWatchBandA16 + (wide_ != nullptr ? wide_[fr] : 0));
    uint8_t need = own ? kTrackOver : kWatchOver;
    int16_t rpred = 0;
    bool have_roll = predicted_roll(t_us, &rpred);
    int dn = (int)wrap_a16((int32_t)nose - pred), dr = have_roll ? (int)wrap_a16((int32_t)roll_a16 - rpred) : 0;
    int adn = dn < 0 ? -dn : dn, adr = dr < 0 ? -dr : dr;
    have_off_ = watching && band > 0 && !own;
    last_band_ = band;
    last_off_ = (int16_t)((adn > adr ? adn : adr) > 32767 ? 32767 : (adn > adr ? adn : adr));
    if (watching && band > 0) {
      int big = adn > adr ? adn : adr;
      if (!have_worst_ || big > worst_.d) {
        have_worst_ = true;
        worst_.d = (int16_t)(big > 32767 ? 32767 : big);
        worst_.roll_axis = adr > adn;
        worst_.roll = roll_a16;
        worst_.roll_model = rpred;
        worst_.nose = nose;
        worst_.nose_model = pred;
        worst_.frame = fr;
        worst_.at_ms = (uint32_t)(t_us / 1000u);
      }
    }
    if (watching && band > 0) {
      track_over_ = adn > band ? (uint8_t)(track_over_ + 1) : (uint8_t)0;
      roll_track_over_ = adr > band ? (uint8_t)(roll_track_over_ + 1) : (uint8_t)0;
      if (track_over_ >= need || roll_track_over_ >= need) {
        fired_ = off_path_ = true;
        char d[12], e[12];
        if (own && !(roll_track_over_ >= need && track_over_ < need)) {
          const char* name = t_->frame_names != nullptr ? t_->frame_names[fr] : "";
          format(why_, sizeof why_, "off the path in %s: nose up %s deg, the model %s (band %s)", name, deg(a, nose),
                 deg(b, pred), deg(c, band));
        } else {
          format(why_, sizeof why_,
                 "OFF BALANCE at %u.%02u s in frame %u: roll %s deg (the model %s), nose up %s (the model %s), band %s",
                 (unsigned)(t_us / 1000000u), (unsigned)(t_us / 10000u % 100u), (unsigned)fr, deg(a, roll_a16),
                 deg(b, rpred), deg(c, nose), deg(d, pred), deg(e, band));
        }
        return why_;
      }
    }
    if (watching && t_->rate_max_a16 > 0) {
      int up = -(int)rate_pitch_a16;  // the nose rising
      rate_over_ = up > t_->rate_max_a16 ? (uint8_t)(rate_over_ + 1) : (uint8_t)0;
      if (rate_over_ >= 2) {
        fired_ = true;
        format(why_, sizeof why_, "nose rising %s deg/s past %s at nose up %s deg", deg(a, (int16_t)up),
               deg(b, t_->rate_max_a16), deg(c, nose));
        return why_;
      }
    }
  }
  int aroll = roll_a16 < 0 ? -roll_a16 : roll_a16;
  if (t_->roll_max_a16 > 0 && aroll > t_->roll_max_a16) {
    if (++over_ >= 2) {
      fired_ = true;
      format(why_, sizeof why_, "roll %s deg past %s", deg(a, roll_a16), deg(b, t_->roll_max_a16));
      return why_;
    }
  } else {
    over_ = 0;
  }
  for (uint8_t i = 0; i < n_; i++) {
    const TrickGuard& g = t_->guards[i];
    if (g.push_a16 <= 0) continue;
    if (t_us < move_us_[i]) {
      roll0_[i] = roll_a16;
      have_roll0_[i] = true;
    } else if (t_us < from_us_[i]) {
      if (!have_roll0_[i]) {
        roll0_[i] = roll_a16;
        have_roll0_[i] = true;
      }
      int d = (int)roll_a16 - roll0_[i];
      push_over_[i] = (d > g.push_a16 || -d > g.push_a16) ? (uint8_t)(push_over_[i] + 1) : (uint8_t)0;
      if (push_over_[i] >= 2) {
        fired_ = true;
        format(why_, sizeof why_, "guard %s: roll %s deg, %s while it moved (limit %s)", g.name, deg(a, roll_a16),
               deg(b, (int16_t)d), deg(c, g.push_a16));
        return why_;
      }
    }
  }
  for (uint8_t i = 0; i < n_; i++) {
    if (done_[i]) continue;
    const TrickGuard& g = t_->guards[i];
    if (t_us >= from_us_[i] && t_us <= decide_us_[i]) {
      if (aroll > g.roll_a16) {
        done_[i] = fired_ = true;
        format(why_, sizeof why_, "guard %s: roll %s deg past %s", g.name, deg(a, roll_a16), deg(b, g.roll_a16));
        return why_;
      }
      sum_[i] += -pitch_a16;
      count_[i]++;
    } else if (t_us > decide_us_[i]) {
      done_[i] = true;
      if (count_[i] == 0) {
        fired_ = true;
        format(why_, sizeof why_, "guard %s: no TELEMETRY during its hold", g.name);
        return why_;
      }
      int32_t avg = sum_[i] / (int32_t)count_[i];
      if (avg < g.lo_a16 || avg > g.hi_a16) {
        fired_ = true;
        format(why_, sizeof why_, "guard %s: nose up %s deg outside %s..%s", g.name, deg(a, (int)avg),
               deg(b, g.lo_a16), deg(c, g.hi_a16));
        return why_;
      }
    }
  }
  return nullptr;
}

bool KeySeq::next(TrickKey* k) {
  if (t_ == nullptr || done_) return false;
  for (;;) {
    const Keyframe& f = t_->frames[frame_];
    uint8_t ease = f.flags & kEasingMask;
    if (phase_ == 0) {  // the move
      uint32_t n = phase_ticks(f.dur, speed_);
      if (ease == kStep && n > 1) {
        at_ += 1;  // the jump on the first tick (the safety slew paces it), then wait (phase 1)
        phase_ = 1;
        *k = {at_, frame_, kLinear, false};
        return true;
      }
      at_ += n;
      phase_ = 2;
      *k = {at_, frame_, ease == kCosine ? kCosine : kLinear, false};
      return true;
    }
    if (phase_ == 1) {  // a step's wait at its target
      at_ += phase_ticks(f.dur, speed_) - 1;
      phase_ = 2;
      *k = {at_, frame_, kLinear, true};
      return true;
    }
    // the hold, then the next frame in play order
    phase_ = 0;
    uint32_t h = phase_ticks(f.hold, speed_);
    bool emit = h > 0;
    if (emit) at_ += h;
    TrickKey hk = {at_, frame_, kLinear, true};
    bool again = false;
    if (frame_ == t_->loop_end) {
      plays_ = (uint8_t)(plays_ + 1 < 254 ? plays_ + 1 : 254);
      again = t_->repeats == kRepeatForever || plays_ < t_->repeats;
    }
    if (again)
      frame_ = t_->loop_start;
    else if (++frame_ >= t_->n_frames)
      done_ = true;
    if (emit) {
      *k = hk;
      return true;
    }
    if (done_) return false;
  }
}

int16_t trick_angle(const Trick& t, uint8_t f, uint8_t k, bool mirror) {
  uint8_t src = mirror ? kMirror[k] : k;
  for (int i = f; i >= 0; i--) {
    int8_t v = t.frames[i].ang[src];
    if (v == kAngleUnchanged) continue;
    if (mirror && (k == 0 || k == 2)) v = (int8_t)-v;
    return (int16_t)(v * 16);
  }
  return KILO_HEAD_NOT_HELD;
}

}  // namespace tricks
}  // namespace kilo
