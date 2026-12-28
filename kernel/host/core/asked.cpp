// asked: the records of the watch's inputs (PATH, its WAYs, EXPECTED's clock) for a play whose recording has none
// (before host.walk_format 12), or with what today's model says of its keys: the frames its POSE keys were, the
// predictor asked again (engine/predict.h) from the posture he started in, the path made of its answer by the code that
// makes it on Kilo (tricks/path.h), on the watch's clock by the board's ticks. The replay (replay.h) then runs the watch on them as on any recording. What an old recording says of its
// own model the reader says (record/old_text.h paths).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <memory>
#include "engine/maker.h"
#include "engine/posture.h"
#include "engine/predict.h"
#include "record/old_text.h"
#include "asked.h"
#include "recording.h"
#include "state/kilo.h"
#include "tricks/path.h"
#include "watch/records.h"

using namespace kilo;
using namespace kilo::recording;
using planner::real;

namespace {

constexpr int kFrames = tricks::kMaxFrames;  // the predictor's at once
constexpr int64_t kKeyBeforeUs = 100000, kNoEndUs = 30000000;

int32_t unwrap(uint16_t tick, int32_t near) { return near + (int16_t)(uint16_t)(tick - (uint16_t)near); }
int16_t a16(real deg) { return (int16_t)planner::round_i(deg * 16); }

struct Frame {
  int32_t dur = 0, hold = 0, first = 0, last = 0;  // ticks; its first and last key's tick
  bool eased = false, down = false;
  int8_t ang[engine::kJoints] = {};
  int16_t pitch = 0, roll = 0;  // as its key carried them
};

// The posture he starts from: as the mind held it, else the one whose attitude is nearest his first reading.
uint8_t posture_before(const Recording& r, int64_t t_us) {
  uint8_t is = 0xFF;
  for (const auto& p : r.of<kilo_now_posture_t>(KILO_WALK_RECORD_POSTURE)) {
    if (p.t_us >= t_us) break;
    const uint8_t s = p.v.state, a = p.v.posture;
    is = s == KILO_ESTIMATE_STATE_STANDING  ? (uint8_t)KILO_POSTURE_STAND
         : s == KILO_ESTIMATE_STATE_SITTING ? (uint8_t)KILO_POSTURE_SIT
         : s == KILO_ESTIMATE_STATE_RESTING ? (uint8_t)KILO_POSTURE_REST
         : a == KILO_POSTURE_STANCE         ? (uint8_t)KILO_POSTURE_STAND
         : a == KILO_POSTURE_STAND || a == KILO_POSTURE_SIT || a == KILO_POSTURE_REST ? a
                                                                                      : (uint8_t)0xFF;
  }
  return is;
}

struct Rows {
  std::vector<uint8_t> v;
  template <class T>
  void put(uint8_t kind, int64_t t_us, const T& x) {
    raw(kind, t_us, (const uint8_t*)&x, sizeof x);
  }
  void raw(uint8_t kind, int64_t t_us, const uint8_t* p, uint32_t n) {
    v.push_back(kind);
    v.insert(v.end(), (const uint8_t*)&t_us, (const uint8_t*)&t_us + 8);
    v.insert(v.end(), (const uint8_t*)&n, (const uint8_t*)&n + 4);
    v.insert(v.end(), p, p + n);
  }
};

}  // namespace

extern "C" int kr_nearest_posture(double nose_up, double roll) {
  int best = KILO_POSTURE_STAND;
  double least = 1e9;
  for (int p : {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST}) {
    real pitch = 0, right_up = 0;
    if (!engine::posture_attitude((uint8_t)p, &pitch, &right_up)) continue;
    const double d = hypot(nose_up + pitch, roll - right_up);
    if (d < least) least = d, best = p;
  }
  return best;
}

namespace kilo {
namespace recording {
namespace {

// The trick's frames as the recording says them (PLAY_FRAME, PLAY_START), in play order.
struct Said {
  int32_t dur, hold;  // ticks, as played
  bool down;
};
std::vector<Said> said_frames(const Recording& r, const Play& play, int64_t lo, int64_t hi) {
  std::vector<Said> each, out;
  std::vector<std::string> names;
  const uint8_t speed = play.speed > 0 ? (uint8_t)play.speed : tricks::kSpeedUnity;
  if (play.run == 0) return out;
  for (const auto& f : r.of<kilo_rec_play_frame_t>(KILO_WALK_RECORD_PLAY_FRAME)) {
    if (f.v.run != play.run || f.t_us < lo || f.t_us > hi || f.v.frame != each.size()) continue;
    each.push_back({(int32_t)tricks::phase_ticks(f.v.dur, speed), (int32_t)tricks::phase_ticks(f.v.hold, speed), false});
    names.emplace_back(r.text(*f.item, 0));
  }
  std::vector<const char*> as;
  for (const std::string& n : names) as.push_back(n.c_str());
  for (int f = engine::way_down_from(play.trick.c_str(), as.data(), (int)as.size()); f < (int)each.size(); f++) each[(size_t)f].down = true;
  size_t loop_start = 0, loop_end = 0, plays = 1;
  for (const auto& p : r.of<kilo_rec_play_start_t>(KILO_WALK_RECORD_PLAY_START))
    if (p.v.run == play.run) loop_start = p.v.loop_start, loop_end = p.v.loop_end, plays = std::max(1, (int)p.v.repeats);
  if (loop_start > loop_end || loop_end >= each.size()) return each;
  out.assign(each.begin(), each.begin() + (long)loop_end + 1);
  for (size_t k = 1; k < plays && out.size() <= watch::kMaxSegments; k++)
    out.insert(out.end(), each.begin() + (long)loop_start, each.begin() + (long)loop_end + 1);
  out.insert(out.end(), each.begin() + (long)loop_end + 1, each.end());
  return out;
}

Frame frame_of(const kilo_pose_t& k) {
  Frame f;
  for (int j = 0; j < 3; j++) f.ang[j] = k.head[j] == KILO_HEAD_NOT_HELD ? tricks::kAngleUnchanged : (int8_t)lround(k.head[j] / 16.0);
  for (int l = 0; l < 4; l++) {
    f.ang[3 + l] = (int8_t)lround(k.leg[2 * l] / 16.0);
    f.ang[7 + l] = (int8_t)lround(k.leg[2 * l + 1] / 16.0);
  }
  f.eased = (k.flags & KILO_POSE_FLAGS_EASE) != 0;
  f.pitch = k.pitch;
  f.roll = k.roll;
  return f;
}
bool same_pose(const Frame& a, const Frame& b) { return memcmp(a.ang, b.ang, sizeof a.ang) == 0; }

// The keys as the frames said: one where a frame arrives (more on a way he is not quick enough for in one), one where
// its stay ends. What a frame came later than its way takes, he stayed in the one before (a gate, a hold). A key at the
// tick of the one before it takes its place: he was stopped there. False: they are not those frames.
bool as_said(const std::vector<Frame>& keys, const std::vector<Said>& said, int32_t tick, std::vector<Frame>* out) {
  size_t n = 1, i = 0;
  while (n < keys.size() && keys[n].first > keys[n - 1].first) n++;
  for (const Said& s : said) {
    if (i == n) break;
    while (i + 1 < n && keys[i].first - tick < s.dur) i++;
    Frame f = keys[i++];
    f.dur = f.first - tick;
    f.down = s.down;
    if ((f.dur < s.dur && i < n) || (f.dur > s.dur && out->empty())) return false;
    if (f.dur > s.dur) out->back().hold += f.dur - s.dur, f.dur = s.dur;
    tick = f.first;
    if (s.hold > 0 && i < n) {
      if (!same_pose(keys[i], f)) return false;
      f.last = keys[i++].first;
      f.hold = f.last - tick;
      tick = f.last;
    }
    out->push_back(f);
  }
  return i == n;
}

// The keys alone: a frame stays while its pose comes again.
std::vector<Frame> by_pose(const std::vector<Frame>& keys, int32_t tick) {
  std::vector<Frame> out;
  for (Frame f : keys) {
    const int32_t at = f.first, dur = std::max(1, at - tick);
    tick = at;
    if (!out.empty() && same_pose(out.back(), f) && out.back().hold + dur <= 255) {
      out.back().hold += dur;
      out.back().last = at;
      continue;
    }
    f.dur = dur;
    out.push_back(f);
  }
  return out;
}

// What a get-up expected of itself, a frame each: nose up and roll (a16), as its keys were (mirrored with them).
struct OwnPath {
  std::vector<int16_t> nose_up, roll;
};
OwnPath own_path(const Recording& r, const std::vector<PathFrame>& said, bool mirror, int64_t lo, int64_t hi) {
  OwnPath out;
  for (const PathFrame& f : said)
    if (f.own) out.nose_up.push_back(a16((real)f.nose_up)), out.roll.push_back(a16((real)(mirror ? -f.own_roll : f.own_roll)));
  if (!out.roll.empty()) return out;
  for (const auto& w : r.of<kilo_rec_way_t>(KILO_WALK_RECORD_WAY)) {
    if (w.t_us < lo || w.t_us > hi || w.v.i != out.roll.size()) continue;
    out.nose_up.push_back((int16_t)-w.v.pitch), out.roll.push_back(w.v.roll);
  }
  return out;
}

}  // namespace

std::unique_ptr<watch::Path> asked_path(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap,
                                        std::vector<const Item*>* tel) {
  *o = {};
  const int64_t play_us = play.play_us;
  // to where he was stopped: the keys from there on are the way down or back, which the watch is given anew
  int64_t end = play.end_us != kNoTime ? play.end_us : play_us + kNoEndUs;
  bool stopped = false;
  for (int64_t at : {play.stop_us, play.watch_stop_us})
    if (at != kNoTime && at < end) end = at, stopped = true;

  std::vector<Frame> keys;
  uint8_t flags = 0;
  for (const Item& i : r.items()) {
    if (i.t_us > end) break;
    if (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_TELEMETRY && i.t_us >= play_us && !(i.flags & Item::kOld)) tel->push_back(&i);
    if (i.kind != KILO_WALK_RECORD_TX || i.msg != KILO_MSG_POSE || i.t_us < play_us - kKeyBeforeUs || (i.flags & Item::kOld)) continue;
    const kilo_pose_t k = r.as<kilo_pose_t>(i);
    if ((k.flags & 0x0F) != 0x0F) continue;  // (a walk's feet)
    flags |= k.flags;
    keys.push_back(frame_of(k));
    keys.back().first = keys.back().last = k.tick;
  }
  o->keys = (int32_t)keys.size();
  if (keys.empty() || tel->empty()) return nullptr;
  o->get_up = (flags & KILO_POSE_FLAGS_FALL_OK) != 0;
  const auto first = r.as<kilo_telemetry_t>(*(*tel)[0]);
  for (size_t i = 0; i < keys.size(); i++) keys[i].first = keys[i].last = unwrap((uint16_t)keys[i].first, i == 0 ? first.tick : keys[i - 1].first);
  o->base_tick = play.base_tick >= 0 ? unwrap((uint16_t)play.base_tick, keys[0].first) : keys[0].first - 1;

  // the frames they were, by what the recording says of the trick; else by the keys alone, and then nothing is known
  // of a way down
  const int64_t from_us = std::min(play.begin_us, play_us) - kKeyBeforeUs;
  const std::vector<Said> trick = said_frames(r, play, from_us, end);
  std::vector<Frame> fs;
  o->named = !trick.empty() && as_said(keys, trick, o->base_tick, &fs);
  if (!o->named) fs = by_pose(keys, o->base_tick);
  const int n = std::min({(int)fs.size(), (int)watch::kMaxSegments, cap});

  // each a trick's length: today's predictor asked as the player asks it, and what the player makes of that
  const std::vector<PathFrame> said = paths(r, from_us, end + kKeyBeforeUs);
  const engine::Checks checks = engine::checks_of(play.trick.c_str());
  o->own_checks = checks == engine::Checks::Own;
  const OwnPath lying = o->get_up ? own_path(r, said, play.mirror, from_us, end) : OwnPath();
  if (o->get_up && (!o->named || (int)lying.roll.size() < n)) return nullptr;  // (what it expected of itself is not said)
  const auto modelled = std::count_if(said.begin(), said.end(), [](const PathFrame& f) { return f.modelled & 1; });
  own = o->get_up || (own && modelled != 0 && (fs[0].pitch != 0 || fs[0].roll != 0));
  o->own = own;
  double stand = 0;
  for (const PathFrame& f : said) stand = std::max(stand, f.nose_up);
  uint8_t from = posture_before(r, play_us);
  if (from == 0xFF) from = (uint8_t)kr_nearest_posture(-first.pitch / 16.0, first.roll / 16.0);
  o->start = from;
  state::Moment start;
  engine::posture_moment(from, &start);
  const auto body = std::make_unique<planner::BodyModel>();
  auto path = std::make_unique<watch::Path>();
  o->margin_mm = 1e9;
  o->load_joint = -1;
  for (int lo = 0; lo < n; lo += kFrames) {
    tricks::Keyframe kf[kFrames] = {};
    uint8_t land[kFrames];
    tricks::Trick t = {};
    t.name = play.trick.c_str();
    t.legacy = "";
    t.n_frames = (uint8_t)std::min(kFrames, n - lo);
    t.repeats = 1;
    t.end_posture = KILO_POSTURE_STAND;
    t.frames = kf;
    t.land_to = land;
    for (int i = 0; i < t.n_frames; i++) {
      const Frame& f = fs[(size_t)(lo + i)];
      kf[i].dur = (uint8_t)std::clamp(f.dur, 1, 255);
      kf[i].hold = (uint8_t)std::clamp(f.hold, 0, 255);
      kf[i].flags = f.eased ? tricks::kCosine : tricks::kLinear;
      memcpy(kf[i].ang, f.ang, sizeof kf[i].ang);
      land[i] = f.down ? (uint8_t)i : tricks::kNoLanding;
    }
    t.checks = checks;
    if (o->get_up) {
      auto p = std::make_unique<engine::Prediction>();
      p->n = t.n_frames;
      p->band = a16(engine::kPopWatchBandDeg);
      for (int i = 0; i < t.n_frames; i++) {
        p->at[i].at[watch::kPitch] = (int16_t)-lying.nose_up[(size_t)i];
        p->at[i].at[watch::kRoll] = lying.roll[(size_t)i];
      }
      t.watch_from = engine::kPopWatchFrom;
      t.watch_until = engine::kPopWatchUntil;
      tricks::play_path(t, tricks::kSpeedUnity, *p, path.get());
      break;
    }
    if (checks == engine::Checks::Own) {  // the rear-up: until it stands up at the end
      t.watch_from = engine::kRearWatchFrom;
      t.watch_until = (uint8_t)((o->named ? trick.size() : fs.size()) - 1);
    }
    auto p = std::make_unique<engine::Predictor>();
    if (!p->build(*body, t, false, &start)) return nullptr;
    const engine::Prediction& q = p->result();
    if (q.tips && !o->tips) {
      o->tips = 1;
      snprintf(o->why, sizeof o->why, "%s", q.why != nullptr ? q.why : "");
    }
    if (q.margin < o->margin_mm) o->margin_mm = q.margin, o->margin_frame = lo + q.margin_frame;
    if (q.load_kgcm > o->load_kgcm) o->load_kgcm = q.load_kgcm, o->load_joint = q.load_joint;
    o->over_s += q.over_s;
    if (checks != engine::Checks::Predictor && !p->build(*body, t, false, &start, false)) return nullptr;
    engine::Prediction as = p->result();
    if (own)
      for (int i = 0; i < t.n_frames; i++) {  // with the attitudes of the mind's own model
        const Frame& f = fs[(size_t)(lo + i)];
        // (POSE carried at most 30 deg once: the stand's keys have the path's instead)
        as.at[i].at[watch::kPitch] = stand > 30 && abs(f.pitch) == 30 * 16 ? a16((real)-stand) : f.pitch;
        as.at[i].at[watch::kRoll] = f.roll;
        if (!(said[0].modelled & 2)) continue;
        as.knot_u[i] = 0;  // (a loop played out: its frames are not the trick's one to one)
        if (n != modelled || !said[(size_t)(lo + i)].bent) continue;
        const PathFrame& x = said[(size_t)(lo + i)];
        as.knot_u[i] = (uint8_t)planner::round_i((real)x.knot_u * 255);
        as.knot_pitch[i] = a16((real)x.knot_pitch);
        as.knot_roll[i] = a16((real)x.knot_roll);
      }
    if (lo == 0) tricks::play_path(t, tricks::kSpeedUnity, as, path.get());
    else tricks::play_on(t, tricks::kSpeedUnity, as, path.get());
    for (int i = 0; i < t.n_frames; i++)
      for (int j = 0; j < engine::kJoints; j++)
        if (kf[i].ang[j] != tricks::kAngleUnchanged) start.joint[j] = (int16_t)(kf[i].ang[j] * 16);
  }
  path->cut = stopped || n < (int)fs.size();
  path->may_hold = false;  // (the keys lie where they were played, holds and all)
  for (int f = 0; f < n; f++) {
    const watch::Segment& w = path->seg[f];
    frames[f] = {fs[(size_t)f].first - o->base_tick, fs[(size_t)f].last - o->base_tick, w.at[watch::kPitch] / 16.0, w.at[watch::kRoll] / 16.0, w.support};
  }
  o->n = n;
  return path;
}

}  // namespace recording
}  // namespace kilo

extern "C" int kr_own_checks(const char* name) { return engine::checks_of(name) == engine::Checks::Own; }

extern "C" uint8_t* kr_ask(const void* h, int64_t play_us, int own, kr_asked* o, kr_asked_frame* frames, int cap, uint32_t* n_out) {
  *n_out = 0;
  const Recording& r = *static_cast<const Recording*>(h);
  const std::vector<Play> all = plays(r);
  const auto play = std::find_if(all.begin(), all.end(), [&](const Play& p) { return p.play_us == play_us; });
  std::vector<const Item*> tel;
  *o = {};
  const auto path = play == all.end() ? nullptr : asked_path(r, *play, own != 0, o, frames, cap, &tel);
  if (path == nullptr) return nullptr;
  const int n = o->n;

  Rows rows;
  rows.put(KILO_WALK_RECORD_PATH, play_us, watch::path_record(*path, true));
  for (int f = 0; f < n; f++) rows.put(KILO_WALK_RECORD_WAY, play_us, watch::way_record(*path, (uint8_t)f));
  for (const Item* i : tel) {
    const uint8_t head[2] = {i->msg, i->seq};
    std::vector<uint8_t> frame(head, head + 2);
    frame.insert(frame.end(), r.payload(*i), r.payload(*i) + i->len);
    rows.raw(KILO_WALK_RECORD_RX, i->t_us, frame.data(), (uint32_t)frame.size());
    const uint16_t of = r.as<kilo_telemetry_t>(*i).tick;
    const int32_t at = unwrap(of, o->base_tick);
    kilo_rec_expected_t e = {};
    e.tick = of;
    e.at_ms = (uint32_t)std::max(0, at - o->base_tick) * KILO_TICK_MS;
    e.move = KILO_WATCH_MOVE_PLAY;
    rows.put(KILO_WALK_RECORD_EXPECTED, i->t_us, e);
  }
  uint8_t* out = (uint8_t*)malloc(rows.v.size() + 1);
  memcpy(out, rows.v.data(), rows.v.size());
  *n_out = (uint32_t)rows.v.size();
  return out;
}
