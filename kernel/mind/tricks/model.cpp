#include "tricks/model.h"
#include "link/consts.h"
#include "proto/crc16.h"
#include "util/fmt.h"
#include "util/mem.h"
#include "util/str.h"
#include "planner/fmath.h"
#include "engine/predict.h"
#include "watch/stages.h"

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

MoveId move_of(const char* played) {
  static const char* const kVariants[][2] = {{"paw_wash", "wash_face"}, {"paw_wash_sit", "wash_face"}, {"pee_stand", "pee"},
                                             {"pee_sit", "pee"},        {"stretch_stand", "stretch"},  {"stretch_sit", "stretch"}};
  static const char* const kNoDesign[] = {
      "be_resting",                // lying down is never refused for what is learned
      "alive_sit", "alive_stand",  // the idle layer's small moves: drawn anew each time
      kBoardChange,
      // moves he has no more, in the recordings of his first body
      "alive_check_around_sit", "alive_pee_sit", "alive_sniff_sit", "alive_stretch_sit", "alive_wash_face_sit",
      "intent_righting_back", "rear_up_3"};
  MoveId is = {played};
  if (played == nullptr) return is;
  for (const auto& v : kVariants)
    if (str_eq(v[0], played)) is.move = v[1];
  for (const MoveDesign& d : kDesigns)
    if (str_eq(d.name, is.move)) is.design = d.design, is.known = true;
  for (const char* name : kNoDesign) is.known = is.known || str_eq(name, played);
  return is;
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
  if ((t.flags & kTrickFallOk) && (t.own == nullptr || t.own->n != t.n_frames))
    return "a move the predictor does not follow (FALL_OK) says itself what the model has of every frame";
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

TooFast too_fast(const planner::BodyModel& m, const Trick& t, uint8_t speed_q6, const engine::Prediction& p) {
  const planner::real follow = (planner::real)(m.balance.slew_deg_per_tick * 1000) / KILO_TICK_MS;  // deg/s
  TooFast out;
  out.follows = (int16_t)planner::round_i(follow);
  for (uint8_t f = 1; f < t.n_frames; f++) {
    uint32_t ticks = phase_ticks(t.frames[f].dur, speed_q6);
    if (ticks == 0) continue;
    planner::real s = (planner::real)ticks * KILO_TICK_MS / 1000;
    planner::real peak = (t.frames[f].flags & kEasingMask) == kCosine ? planner::kPi / 2 : 1;
    int32_t dp = 0, dr = 0;
    if (f >= p.n) break;
    const state::Moment* pitch = t.own != nullptr ? t.own->at : p.at;
    dp = wrap_a16(pitch[f].at[state::kPitch] - pitch[f - 1].at[state::kPitch]);
    dr = wrap_a16(p.at[f].at[state::kRoll] - p.at[f - 1].at[state::kRoll]);
    const bool on_roll = (dr < 0 ? -dr : dr) > (dp < 0 ? -dp : dp);
    const int32_t d = on_roll ? dr : dp;
    const planner::real rate = (planner::real)(d < 0 ? -d : d) / 16 / s * peak;
    if (rate <= follow) continue;
    out.at[out.n++] = {f, on_roll, (int16_t)planner::clamp(d < 0 ? -rate : rate, -32767, 32767)};
  }
  return out;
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
