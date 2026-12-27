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

planner::real eased(planner::real u) { return ((planner::real)1 - planner::m_cos(planner::kPi * u)) / 2; }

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

int too_fast(const planner::BodyModel& m, const Trick& t, uint8_t speed_q6, const int16_t* pitch, const int16_t* roll,
             char* out, size_t n) {
  const planner::real follow = (planner::real)(m.balance.slew_deg_per_tick * 1000) / KILO_TICK_MS;  // deg/s
  size_t len = 0;
  int count = 0;
  if (n > 0) out[0] = 0;
  for (uint8_t f = 1; f < t.n_frames; f++) {
    uint32_t ticks = phase_ticks(t.frames[f].dur, speed_q6);
    if (ticks == 0) continue;
    planner::real s = (planner::real)ticks * KILO_TICK_MS / 1000;
    planner::real peak = (t.frames[f].flags & kEasingMask) == kCosine ? planner::kPi / 2 : 1;
    int32_t dp = 0, dr = 0;
    if (t.track_a16 != nullptr) dp = -wrap_a16(t.track_a16[f] - t.track_a16[f - 1]);
    else if (pitch != nullptr) dp = wrap_a16(pitch[f] - pitch[f - 1]);
    if (roll != nullptr) dr = wrap_a16(roll[f] - roll[f - 1]);
    planner::real rp = (planner::real)(dp < 0 ? -dp : dp) / 16 / s * peak;
    planner::real rr = (planner::real)(dr < 0 ? -dr : dr) / 16 / s * peak;
    if (rp <= follow && rr <= follow) continue;
    bool on_pitch = rp >= rr;
    const char* way = on_pitch ? (dp > 0 ? "nose down" : "nose up") : (dr > 0 ? "roll right side up" : "roll left side up");
    char name[8];
    const char* nm = t.frame_names != nullptr ? t.frame_names[f] : name;
    if (t.frame_names == nullptr) format(name, sizeof name, "%u", (unsigned)f);
    if (len < n) len += format(out + len, n - len, "%s%s %s %d deg/s", count ? ", " : "", nm, way,
                               planner::round_i(on_pitch ? rp : rr));
    count++;
  }
  return count;
}

uint64_t board_acts_us(const planner::BodyModel& m) {
  // a low-pass that moves k = 1 / 2^shift of the way each tick: its time constant, tick / -ln(1 - k)
  // (-ln(1 - k) = k + k^2 / 2 + k^3 / 3 + ...)
  planner::real k = (planner::real)1 / (planner::real)(1u << m.balance.lowpass_shift), kn = k, ln = 0;
  for (int n = 1; n <= 40; n++, kn *= k) ln += kn / (planner::real)n;
  planner::real tau_ms = (planner::real)KILO_TICK_MS / ln;
  return (uint64_t)planner::round_i(tau_ms * 1000) + servo_us(m);
}

uint8_t balance_axes(uint8_t support) {
  const uint8_t front = KILO_SUPPORT_FLAGS_LF | KILO_SUPPORT_FLAGS_RF;
  const uint8_t hind = KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB;
  if ((support & 0x0F) == 0x0F) return 3;
  if ((support & hind) != 0 && (support & front) == 0) return 1;
  return 0;
}

void GuardWatch::reset(const planner::BodyModel& m, const Trick& t, uint8_t speed_q6, const int16_t* pitch,
                       const int16_t* roll, const int16_t* wide, const Knots* knots, const Rooms* rooms) {
  m_ = &m;
  board_us_ = board_acts_us(m);
  t_ = &t;
  pitch_ = pitch;
  roll_ = roll;
  wide_ = wide;
  knots_ = knots != nullptr ? *knots : Knots();
  rooms_ = rooms != nullptr ? *rooms : Rooms();
  off_path_ = false;
  have_off_ = false;
  have_worst_ = false;
  worst_ = Worst();
  have_sample_ = false;
  fired_ = false;
  why_[0] = 0;
  have_fy_ = have_prev_ = false;
  // the frame plays in play order (a loop's repeats unrolled, a loop for ever up to kMaxSegments plays)
  nf_ = 0;
  nseg_ = 0;
  have_start_ = have_pred_ = false;
  track_over_ = room_over_ = 0;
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
    uint32_t plays = t.repeats == kRepeatForever ? kMaxSegments : (t.repeats > 1 ? t.repeats : 1u);
    for (uint8_t f = 0; f <= t.loop_end && f < t.n_frames; f++) visit(f);
    for (uint32_t p = 1; p < plays && nseg_ < kMaxSegments; p++)
      for (uint8_t f = t.loop_start; f <= t.loop_end; f++) visit(f);
    for (uint32_t f = t.loop_end + 1u; f < t.n_frames; f++) visit((uint8_t)f);
    nf_ = t.n_frames;
  }
}

int16_t GuardWatch::nose_at(uint8_t frame) const {
  if (t_->track_a16 != nullptr) return t_->track_a16[frame];
  return (int16_t)-pitch_[frame];
}

namespace {
// the knot of the move into segment i's frame applies (the move from the frame before, or from the start)
bool knot_of(const Knots& k, const Trick& t, uint8_t f, bool first, uint8_t before, int which) {
  return k.u != nullptr && k.u[f] != 0 && (first || before + 1 == f) && (which == 1 || t.track_a16 == nullptr);
}
}  // namespace

bool GuardWatch::path_at(uint64_t t, int which, planner::real* a16, uint8_t* seg) const {
  if (nseg_ == 0 || !have_start_) return false;
  if (which == 0 && t_->track_a16 == nullptr && pitch_ == nullptr) return false;
  if (which == 1 && roll_ == nullptr) return false;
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
    if ((t_->frames[f].flags & kEasingMask) == kCosine) u = eased(u);
    // the move's knot (the predictor's path for the move from the frame before, or from where he started):
    // the line goes through it
    if (knot_of(knots_, *t_, f, i == 0, i > 0 ? seg_[i - 1].frame : 0, which)) {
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
    *a16 = (planner::real)a + (planner::real)d * u;
    *seg = i;
    return true;
  }
  return false;
}

void GuardWatch::span(uint8_t i, int which, planner::real* lo, planner::real* hi) const {
  uint8_t f = seg_[i].frame;
  int32_t a = which == 0 ? (i == 0 ? start_a16_ : nose_at(seg_[i - 1].frame)) : (i == 0 ? start_roll_ : roll_[seg_[i - 1].frame]);
  int32_t b = a + wrap_a16((which == 0 ? nose_at(f) : roll_[f]) - a);
  *lo = (planner::real)(a < b ? a : b);
  *hi = (planner::real)(a < b ? b : a);
  if (knot_of(knots_, *t_, f, i == 0, i > 0 ? seg_[i - 1].frame : 0, which)) {
    planner::real k = (planner::real)(a + wrap_a16((which == 0 ? -(int32_t)knots_.pitch[f] : (int32_t)knots_.roll[f]) - a));
    *lo = planner::m_min(*lo, k);
    *hi = planner::m_max(*hi, k);
  }
}

bool GuardWatch::predicted(uint64_t t_us, int16_t* nose_up_a16, uint8_t* frame) const {
  planner::real v = 0;
  uint8_t i = 0;
  if (m_ == nullptr) return false;
  if (!path_at(t_us > servo_dead_us(*m_) ? t_us - servo_dead_us(*m_) : 0, 0, &v, &i)) return false;
  *nose_up_a16 = (int16_t)wrap_a16(planner::round_i(v));
  *frame = seg_[i].frame;
  return true;
}

bool GuardWatch::predicted_roll(uint64_t t_us, int16_t* roll_a16) const {
  planner::real v = 0;
  uint8_t i = 0;
  if (m_ == nullptr) return false;
  if (!path_at(t_us > servo_dead_us(*m_) ? t_us - servo_dead_us(*m_) : 0, 1, &v, &i)) return false;
  *roll_a16 = (int16_t)wrap_a16(planner::round_i(v));
  return true;
}

namespace {
int16_t sat16(long v) { return (int16_t)(v < -32767 ? -32767 : v > 32767 ? 32767 : v); }
}  // namespace

const char* GuardWatch::feed(uint64_t t_us, int16_t pitch_a16, int16_t roll_a16) {
  have_sample_ = false;
  if (t_ == nullptr || fired_) return nullptr;
  char a[12], b[12], c[12], d[12], e[12];
  int16_t nose = (int16_t)-pitch_a16;
  if (!have_start_) {
    start_a16_ = nose;
    start_roll_ = roll_a16;
    have_start_ = true;
  }
  // the body's answer to the path: the servos' dead time, then their lag, stepped in quarter ticks
  uint64_t x = t_us > servo_dead_us(*m_) ? t_us - servo_dead_us(*m_) : 0;
  bool has[2] = {false, false};
  planner::real now[2] = {};
  uint8_t seg = 0;
  for (int w = 0; w < 2; w++) has[w] = path_at(x, w, &now[w], &seg);
  if (!has[0]) return nullptr;
  if (!have_fy_) {
    fy_[0] = now[0];
    fy_[1] = now[1];
    fy_us_ = x;
    have_fy_ = true;
  }
  const uint64_t step = (uint64_t)KILO_TICK_MS * 250u;
  while (fy_us_ < x) {
    uint64_t dt = x - fy_us_ < step ? x - fy_us_ : step;
    fy_us_ += dt;
    planner::real k = 1 - planner::m_exp(-(planner::real)dt / ((planner::real)m_->servo_tau_ms * 1000));
    uint8_t sg = 0;
    for (int w = 0; w < 2; w++) {
      planner::real v = 0;
      if (!has[w] || !path_at(fy_us_, w, &v, &sg)) continue;
      fy_[w] += (planner::real)wrap_a16(planner::round_i(v - fy_[w])) * k;
    }
  }
  int16_t pred = (int16_t)wrap_a16(planner::round_i(fy_[0]));
  int16_t rpred = has[1] ? (int16_t)wrap_a16(planner::round_i(fy_[1])) : roll_a16;
  uint8_t fr = seg_[seg].frame;
  last_pred_ = pred;
  last_frame_ = fr;
  have_pred_ = true;
  bool watching = t_us >= f_from_[t_->watch_from < nf_ ? t_->watch_from : nf_ - 1] &&
                  (t_->watch_until == 0 || t_->watch_until >= nf_ || t_us < f_from_[t_->watch_until]);
  int dn = (int)wrap_a16((int32_t)nose - pred), dr = has[1] ? (int)wrap_a16((int32_t)roll_a16 - rpred) : 0;
  int adn = dn < 0 ? -dn : dn, adr = dr < 0 ? -dr : dr, big = adn > adr ? adn : adr;
  bool fall_ok = (t_->flags & kTrickFallOk) != 0;
  last_band_ = (int16_t)(kAdaptBandA16 + (wide_ != nullptr ? wide_[fr] : 0));
  last_off_ = (int16_t)(big > 32767 ? 32767 : big);
  have_off_ = watching && !fall_ok;
  sample_ = Sample();
  sample_.watch_ms = (uint32_t)(t_us / 1000u);
  sample_.frame = fr;
  sample_.nose_model = pred;
  sample_.roll_model = rpred;
  if (has[1]) sample_.flags |= KILO_WATCH_FLAGS_ROLL_MODELLED;
  have_sample_ = true;
  if (!watching) {
    have_prev_ = false;
    return nullptr;
  }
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
  if (fall_ok) {  // the get-up, lying: its own band on the nose up
    track_over_ = t_->track_band_a16 > 0 && big > t_->track_band_a16 ? (uint8_t)(track_over_ + 1) : (uint8_t)0;
    sample_.flags |= KILO_WATCH_FLAGS_WATCHED | KILO_WATCH_FLAGS_OWN_BAND;
    if (t_->track_band_a16 > 0 && big > t_->track_band_a16) sample_.flags |= KILO_WATCH_FLAGS_PAST;
    sample_.room[0] = sample_.room[1] = t_->track_band_a16;
    sample_.over = track_over_;
    if (track_over_ < kTrackOver) return nullptr;
    fired_ = off_path_ = true;
    const char* name = t_->frame_names != nullptr ? t_->frame_names[fr] : "";
    format(why_, sizeof why_,
           "OFF BALANCE at %u.%02u s in frame %u (%s): roll %s (the model %s), nose up %s (the model %s), band %s",
           (unsigned)(t_us / 1000000u), (unsigned)(t_us / 10000u % 100u), (unsigned)fr, name, deg(a, roll_a16),
           deg(b, rpred), deg(c, nose), deg(d, pred), deg(e, t_->track_band_a16));
    return why_;
  }
  if (rooms_.deg == nullptr || rooms_.support == nullptr) return nullptr;
  // the rule (model.h): per axis (TELEMETRY's: 0 the roll, 1 the pitch nose down)
  uint8_t f0 = seg > 0 ? seg_[seg - 1].frame : fr;
  uint8_t support = (uint8_t)(rooms_.support[fr] & rooms_.support[f0]);
  uint8_t axes = balance_axes(support);
  planner::real err[2] = {(planner::real)dr, (planner::real)-dn};
  planner::real meas[2] = {(planner::real)roll_a16, (planner::real)pitch_a16};
  const uint64_t board_us = board_us_;
  const planner::real reach = (planner::real)(m_->balance.max_corr_deg * 16);
  const planner::real follow = (planner::real)(m_->balance.slew_deg_per_tick * 16 * 1000) / KILO_TICK_MS;  // a16/s
  int past = -1;
  planner::real rate[2] = {}, ahead[2] = {}, room[2] = {};
  bool takes[2] = {};
  uint64_t lead[2] = {};
  for (int w = 0; w < 2; w++) {
    if (w == 0 && !has[1]) continue;
    planner::real dt = have_prev_ && t_us > prev_us_ ? (planner::real)(t_us - prev_us_) / 1e6f : 0;
    rate[w] = dt > 0 ? (err[w] - prev_err_[w]) / dt : 0;
    takes[w] = (axes & (1u << w)) != 0 && planner::m_fabs(err[w]) <= reach && planner::m_fabs(rate[w]) <= follow;
    lead[w] = takes[w] ? board_us : stop_acts_us(*m_);
    planner::real q = meas[w] + rate[w] * (planner::real)lead[w] / 1e6f;
    planner::real lo = 0, hi = 0;
    span(seg, 1 - w, &lo, &hi);  // span's 0 is the nose up: TELEMETRY pitch is its negative
    if (w == 1) {
      planner::real l = -hi;
      hi = -lo;
      lo = l;
    }
    ahead[w] = q > hi ? q - hi : q < lo ? q - lo : 0;
    room[w] = (planner::real)rooms_.deg[fr][2 * w + (ahead[w] >= 0 ? 0 : 1)];
    if (past < 0 && planner::m_fabs(ahead[w]) > room[w]) past = w;
  }
  prev_err_[0] = err[0];
  prev_err_[1] = err[1];
  prev_us_ = t_us;
  have_prev_ = true;
  room_over_ = past >= 0 ? (uint8_t)(room_over_ + 1) : (uint8_t)0;
  sample_.flags |= KILO_WATCH_FLAGS_WATCHED | (past >= 0 ? KILO_WATCH_FLAGS_PAST : 0) |
                   (takes[0] ? KILO_WATCH_FLAGS_TAKES_ROLL : 0) | (takes[1] ? KILO_WATCH_FLAGS_TAKES_PITCH : 0);
  for (int w = 0; w < 2; w++) {
    sample_.ahead[w] = sat16(planner::round_i(ahead[w]));
    sample_.room[w] = sat16(planner::round_i(room[w]));
  }
  sample_.over = room_over_;
  if (room_over_ < kRoomOver) return nullptr;
  fired_ = off_path_ = true;
  // (short: the log's line holds it with the trick's name and ": stopping")
  format(why_, sizeof why_,
         "OFF BALANCE at %u.%02u s in frame %u: the %s %s off at %s deg/s, %s past in %u ms, its room %s (support %u%s)",
         (unsigned)(t_us / 1000000u), (unsigned)(t_us / 10000u % 100u), (unsigned)fr, past == 0 ? "roll" : "pitch",
         deg(a, planner::round_i(err[past])), deg(b, planner::round_i(rate[past])), deg(c, planner::round_i(ahead[past])),
         (unsigned)(lead[past] / 1000u), deg(d, planner::round_i(room[past])), (unsigned)support,
         takes[past] ? ", the board's" : "");
  return why_;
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
