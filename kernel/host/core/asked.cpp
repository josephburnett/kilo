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
#include <map>
#include <memory>
#include "engine/maker.h"
#include "engine/move_records.h"
#include "engine/posture.h"
#include "engine/predict.h"
#include "learn/held.h"
#include "record/old_text.h"
#include "asked.h"
#include "recording.h"
#include "replay.h"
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

// The posture the mind had him in then; 0xFF: none.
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

}  // namespace

extern "C" void kr_tilt_off(double pitch, double roll, double from_pitch, double from_roll, double out[2]) {
  const PitchRoll<double> off = tilt_off_deg(pitch, roll, from_pitch, from_roll);
  out[0] = off.pitch, out[1] = off.roll;
}
extern "C" int kr_nearest_posture(double nose_up, double roll) { return learn::nearest_posture(nose_up, roll); }

namespace kilo {
namespace recording {
namespace {

// The trick's frames as the recording says them, and which are its way down.
struct Said {
  int32_t dur, hold;  // ticks, as played
  bool down;
};
std::vector<Said> said_frames(const Recording& r, const Play& play, int64_t lo, int64_t hi) {
  const std::vector<PlayedFrame> played = played_frames(r, play, lo, hi);
  std::map<int, std::string> names;
  for (const PlayedFrame& f : played) names[f.frame] = f.name;
  std::vector<const char*> as;
  for (const auto& n : names) as.push_back(n.second.c_str());
  const int from = engine::way_down_from(play.trick.c_str(), as.data(), (int)as.size());
  std::vector<Said> out;
  for (const PlayedFrame& f : played) out.push_back({f.dur, f.hold, f.frame >= from});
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

bool foreseen_as(const Recording& r, const Play& play, engine::Foresee* out) {
  for (const auto& x : r.of<kilo_rec_foresee_t>(KILO_WALK_RECORD_FORESEE)) {
    if (x.v.run != play.run || x.t_us < play.begin_us || (play.end_us != kNoTime && x.t_us > play.end_us)) continue;
    *out = engine::foresee_of(x.v);
    return true;
  }
  return false;
}

uint8_t began_from(const Recording& r, const Play& play) {
  engine::Foresee a;
  if (foreseen_as(r, play, &a) && a.known) return engine::posture_of(a.from);
  if (const uint8_t from = posture_before(r, play.play_us); from != 0xFF) return from;
  const int64_t end = play.end_us != kNoTime ? play.end_us : play.play_us + kNoEndUs;
  for (const auto& t : r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY))
    if (t.t_us >= play.play_us && t.t_us <= end) return learn::nearest_posture(-t.v.pitch / 16.0, t.v.roll / 16.0);
  return KILO_POSTURE_STAND;  // (nothing of him in it)
}

std::unique_ptr<watch::Path> asked_path(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap,
                                        std::vector<const Item*>* tel, std::vector<tricks::Keyframe>* sent) {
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
  o->own_path = engine::own_path(play.trick.c_str());
  const OwnPath lying = o->get_up ? own_path(r, said, play.mirror, from_us, end) : OwnPath();
  if (o->get_up && (!o->named || (int)lying.roll.size() < n)) return nullptr;  // (what it expected of itself is not said)
  const auto modelled = std::count_if(said.begin(), said.end(), [](const PathFrame& f) { return f.modelled & 1; });
  own = o->get_up || (own && modelled != 0 && (fs[0].pitch != 0 || fs[0].roll != 0));
  o->own = own;
  double stand = 0;
  for (const PathFrame& f : said) stand = std::max(stand, f.nose_up);
  const uint8_t from = began_from(r, play);
  o->start = from;
  state::Moment start;
  engine::posture_moment(from, &start);
  engine::Foresee kilo;  // (his own predictor had no start before he had read himself)
  const bool known = !foreseen_as(r, play, &kilo) || kilo.known;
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
    if (sent != nullptr) sent->insert(sent->end(), kf, kf + t.n_frames);
    t.nominal_band = engine::nominal_band(play.trick.c_str());
    if (o->get_up) {
      auto p = std::make_unique<engine::Prediction>();
      p->n = t.n_frames;
      p->band = a16(body->righting.watch_band_deg);
      for (int i = 0; i < t.n_frames; i++) {
        p->at[i].at[watch::kPitch] = (int16_t)-lying.nose_up[(size_t)i];
        p->at[i].at[watch::kRoll] = lying.roll[(size_t)i];
      }
      t.watch_from = engine::kPopWatchFrom;
      t.watch_until = engine::kPopWatchUntil;
      tricks::play_path(t, tricks::kSpeedUnity, *p, path.get());
      break;
    }
    if (o->own_path) {  // the rear-up: until it stands up at the end
      t.watch_from = engine::kRearWatchFrom;
      t.watch_until = (uint8_t)((o->named ? trick.size() : fs.size()) - 1);
    }
    auto p = std::make_unique<engine::Predictor>();
    if (!p->build(*body, t, false, known || lo > 0 ? &start : nullptr)) return nullptr;
    const engine::Prediction& q = p->result();
    if (q.tips && !o->tips) {
      o->tips = 1;
      snprintf(o->why, sizeof o->why, "%s", q.why != nullptr ? q.why : "");
    }
    if (q.margin < o->margin_mm) o->margin_mm = q.margin, o->margin_frame = lo + q.margin_frame;
    if (q.load_kgcm > o->load_kgcm) o->load_kgcm = q.load_kgcm, o->load_joint = q.load_joint;
    o->over_s += q.over_s;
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

namespace kilo {
namespace recording {
namespace {

// The records of the watch's inputs, one after the other in time: put(kind, t_us, payload, bytes).
template <class Put>
bool ask(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap, Put&& put) {
  std::vector<const Item*> tel;
  const auto path = asked_path(r, play, own, o, frames, cap, &tel);
  if (path == nullptr) return false;
  const auto typed = [&](uint8_t kind, int64_t t_us, const auto& x) { put(kind, t_us, (const uint8_t*)&x, (uint32_t)sizeof x); };
  typed(KILO_WALK_RECORD_PATH, play.play_us, watch::path_record(*path, true));
  for (int f = 0; f < o->n; f++) typed(KILO_WALK_RECORD_WAY, play.play_us, watch::way_record(*path, (uint8_t)f));
  for (const Item* i : tel) {
    put(KILO_WALK_RECORD_RX, i->t_us, r.payload(*i) - 2, i->len + 2);  // (its type and number are before it)
    const uint16_t of = r.as<kilo_telemetry_t>(*i).tick;
    const int32_t at = unwrap(of, o->base_tick);
    kilo_rec_expected_t e = {};
    e.tick = of;
    e.at_ms = (uint32_t)std::max(0, at - o->base_tick) * KILO_TICK_MS;
    e.move = KILO_WATCH_MOVE_PLAY;
    typed(KILO_WALK_RECORD_EXPECTED, i->t_us, e);
  }
  return true;
}

}  // namespace

std::vector<kr_watched> watched_again(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap) {
  std::vector<kr_watched> out;
  Replay over;
  ask(r, play, own, o, frames, cap, [&](uint8_t kind, int64_t t_us, const uint8_t* p, uint32_t n) {
    over.feed(kind, (uint64_t)t_us, p, n);
    const Replay::Watched* w = kind == KILO_WALK_RECORD_EXPECTED ? over.watched() : nullptr;
    if (w == nullptr) return;
    kr_watched x = {};
    x.t_us = t_us, x.move = w->e.move, x.tick = w->e.tick, x.at_ms = (int32_t)w->e.at_ms, x.frame = w->e.frame;
    x.expected[0] = w->e.roll / 16.0, x.expected[1] = w->e.pitch / 16.0, x.off[0] = w->r.roll / 16.0, x.off[1] = w->r.pitch / 16.0;
    x.watched = (w->j.flags & KILO_JUDGED_FLAGS_WATCHED) != 0;
    x.action = w->j.action, x.rule = w->j.rule, x.axis = w->j.axis;
    out.push_back(x);
  });
  return out;
}

bool asked_load(const Recording& r, const Play& play, double until_s, engine::ServoLoad* out) {
  constexpr int kMost = 128;
  kr_asked says;
  std::vector<kr_asked_frame> frames((size_t)kMost);
  std::vector<const Item*> tel;
  std::vector<tricks::Keyframe> kf;
  if (asked_path(r, play, false, &says, frames.data(), kMost, &tel, &kf) == nullptr) return false;
  int n = 0, at = 0;
  for (; n < says.n && at * KILO_TICK_MS / 1000.0 < until_s; n++) {  // (what he waited before a frame is in its way)
    kf[(size_t)n].dur = (uint8_t)std::clamp(frames[(size_t)n].first - at, 1, 255);
    kf[(size_t)n].hold = (uint8_t)std::clamp(frames[(size_t)n].last - frames[(size_t)n].first, 0, 255);
    at = frames[(size_t)n].last;
  }
  const planner::BodyModel body;
  state::Moment start;
  engine::posture_moment((uint8_t)says.start, &start);
  *out = {};
  for (int lo = 0; lo < n; lo += kFrames) {  // (a longer play in parts, each from where the last ended)
    tricks::Trick t = {};
    t.name = play.trick.c_str(), t.legacy = "";
    t.n_frames = (uint8_t)std::min(kFrames, n - lo);
    t.repeats = 1;
    t.end_posture = KILO_POSTURE_STAND;
    t.frames = &kf[(size_t)lo];
    const auto p = std::make_unique<engine::Predictor>();
    if (!p->build(body, t, false, &start)) return false;
    out->add(p->result().load, 1);
    for (int i = 0; i < t.n_frames; i++)
      for (int j = 0; j < engine::kJoints; j++)
        if (t.frames[i].ang[j] != tricks::kAngleUnchanged) start.joint[j] = (int16_t)(t.frames[i].ang[j] * 16);
  }
  return n > 0;
}

}  // namespace recording
}  // namespace kilo

extern "C" int kr_own_path(const char* name) { return engine::own_path(name); }

extern "C" uint8_t* kr_ask(const void* h, int64_t play_us, int own, kr_asked* o, kr_asked_frame* frames, int cap, uint32_t* n_out) {
  *n_out = 0;
  const Recording& r = *static_cast<const Recording*>(h);
  const std::vector<Play> all = plays(r);
  const auto play = std::find_if(all.begin(), all.end(), [&](const Play& p) { return p.play_us == play_us; });
  *o = {};
  std::vector<uint8_t> rows;
  const auto put = [&](uint8_t kind, int64_t t_us, const uint8_t* p, uint32_t n) {
    rows.push_back(kind);
    rows.insert(rows.end(), (const uint8_t*)&t_us, (const uint8_t*)&t_us + 8);
    rows.insert(rows.end(), (const uint8_t*)&n, (const uint8_t*)&n + 4);
    rows.insert(rows.end(), p, p + n);
  };
  if (play == all.end() || !ask(r, *play, own != 0, o, frames, cap, put)) return nullptr;
  uint8_t* out = (uint8_t*)malloc(rows.size() + 1);
  memcpy(out, rows.data(), rows.size());
  *n_out = (uint32_t)rows.size();
  return out;
}
