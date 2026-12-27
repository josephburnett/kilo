// asked: the records of the watch's inputs (PATH, its WAYs, EXPECTED's clock) for a play whose recording has none
// (before host.walk_format 12), or with what today's model says of its keys: the frames its POSE keys were, the
// predictor asked again (engine/predict.h) from the posture he started in, on the watch's clock by the board's
// ticks. The replay (replay.h) then runs the watch on them as on any recording. What an old recording says of its
// own model the reader says (record/old_text.h paths).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <memory>
#include "engine/posture.h"
#include "engine/predict.h"
#include "record/old_text.h"
#include "asked.h"
#include "recording.h"
#include "state/kilo.h"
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
  bool eased = false;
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

std::unique_ptr<watch::Path> asked_path(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap,
                                        std::vector<const Item*>* tel) {
  *o = {};
  const int64_t play_us = play.play_us;
  // to where he was stopped: the keys from there on are the way down or back, which the watch is given anew
  int64_t end = play.end_us != kNoTime ? play.end_us : play_us + kNoEndUs;
  bool stopped = false;
  for (int64_t at : {play.stop_us, play.watch_stop_us})
    if (at != kNoTime && at < end) end = at, stopped = true;

  // his readings, and the keys as the frames they were (a hold's key: the pose again)
  std::vector<At<kilo_pose_t>> keys;
  for (const Item& i : r.items()) {
    if (i.t_us > end) break;
    if (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_TELEMETRY && i.t_us >= play_us && !(i.flags & Item::kOld)) tel->push_back(&i);
    if (i.kind != KILO_WALK_RECORD_TX || i.msg != KILO_MSG_POSE || i.t_us < play_us - kKeyBeforeUs || (i.flags & Item::kOld)) continue;
    const kilo_pose_t k = r.as<kilo_pose_t>(i);
    if ((k.flags & 0x0F) == 0x0F) keys.push_back({i.t_us, k, &i});  // (else a walk's feet)
  }
  o->keys = (int32_t)keys.size();
  if (keys.empty() || tel->empty()) return nullptr;
  for (const auto& k : keys)
    if (k.v.flags & KILO_POSE_FLAGS_FALL_OK) o->get_up = 1;
  if (o->get_up) return nullptr;  // (no predictor: its gates are its closed loop)
  const auto first = r.as<kilo_telemetry_t>(*(*tel)[0]);
  int32_t tick = first.tick;
  std::vector<Frame> fs;
  for (size_t i = 0; i < keys.size(); i++) {
    const kilo_pose_t& k = keys[i].v;
    const int32_t at = unwrap(k.tick, tick);
    if (i == 0) {
      tick = play.base_tick >= 0 ? unwrap((uint16_t)play.base_tick, at) : at - 1;
      o->base_tick = tick;
    }
    Frame f;
    for (int j = 0; j < 3; j++) f.ang[j] = k.head[j] == KILO_HEAD_NOT_HELD ? tricks::kAngleUnchanged : (int8_t)lround(k.head[j] / 16.0);
    for (int l = 0; l < 4; l++) {
      f.ang[3 + l] = (int8_t)lround(k.leg[2 * l] / 16.0);
      f.ang[7 + l] = (int8_t)lround(k.leg[2 * l + 1] / 16.0);
    }
    const int32_t dur = std::max(1, at - tick);
    tick = at;
    if (!fs.empty() && memcmp(fs.back().ang, f.ang, sizeof f.ang) == 0) {
      fs.back().hold += dur;
      fs.back().last = at;
      continue;
    }
    f.dur = dur;
    f.first = f.last = at;
    f.eased = (k.flags & KILO_POSE_FLAGS_EASE) != 0;
    f.pitch = k.pitch;
    f.roll = k.roll;
    fs.push_back(f);
  }
  const int n = std::min({(int)fs.size(), (int)watch::kMaxSegments, cap});

  // the predictor, a trick's length at a time
  uint8_t from = posture_before(r, play_us);
  if (from == 0xFF) from = (uint8_t)kr_nearest_posture(-first.pitch / 16.0, first.roll / 16.0);
  o->start = from;
  engine::Joints start;
  engine::posture_joints(from, &start);
  std::vector<engine::Prediction> pred;
  const auto body = std::make_unique<planner::BodyModel>();
  o->margin_mm = 1e9;
  o->load_joint = -1;
  for (int lo = 0; lo < n; lo += kFrames) {
    tricks::Keyframe kf[kFrames] = {};
    tricks::Trick t = {};
    t.name = "given";
    t.legacy = "";
    t.n_frames = (uint8_t)std::min(kFrames, n - lo);
    t.loop_end = 0;
    t.repeats = 1;
    t.end_posture = KILO_POSTURE_STAND;
    t.frames = kf;
    for (int i = 0; i < t.n_frames; i++) {
      kf[i].dur = (uint8_t)std::clamp(fs[lo + i].dur, 1, 255);
      kf[i].hold = (uint8_t)std::clamp(fs[lo + i].hold, 0, 255);
      kf[i].flags = fs[lo + i].eased ? tricks::kCosine : tricks::kLinear;
      memcpy(kf[i].ang, fs[lo + i].ang, sizeof kf[i].ang);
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
    pred.push_back(q);
    for (int i = 0; i < t.n_frames; i++)
      for (int j = 0; j < engine::kJoints; j++)
        if (kf[i].ang[j] != tricks::kAngleUnchanged) start.a[j] = kf[i].ang[j];
  }

  // the path; own: with the attitudes of the mind's own model where the recording has them
  const int64_t from_us = std::min(play.begin_us, play_us) - kKeyBeforeUs;
  const std::vector<PathFrame> said = paths(r, from_us, end + kKeyBeforeUs);
  const auto modelled = std::count_if(said.begin(), said.end(), [](const PathFrame& f) { return f.modelled & 1; });
  own = own && modelled != 0 && (fs[0].pitch != 0 || fs[0].roll != 0);
  o->own = own;
  double stand = 0;
  for (const PathFrame& f : said) stand = std::max(stand, f.nose_up);
  std::vector<std::string> names;
  for (const auto& f : r.of<kilo_rec_play_frame_t>(KILO_WALK_RECORD_PLAY_FRAME))
    if (f.v.run == play.run && f.t_us >= from_us && f.t_us <= end && !r.text(*f.item, 0).empty()) names.emplace_back(r.text(*f.item, 0));
  // its landing: the frames of its own way down by their names (engine/rear.h; a design without "lower" had none)
  const bool rear = play.trick == "rear_up";
  const int lower = (int)(std::find(names.begin(), names.end(), "lower") - names.begin());
  o->named = !rear || (stopped ? n <= (int)names.size() : n == (int)names.size());
  auto path = std::make_unique<watch::Path>();
  path->move = KILO_WATCH_MOVE_PLAY;
  path->predicted[0] = path->predicted[1] = path->rooms = true;
  path->n = (uint8_t)n;
  path->cut = stopped || n < (int)fs.size();
  uint32_t ms = 0;
  for (int f = 0; f < n; f++) {
    const engine::Prediction& q = pred[(size_t)(f / kFrames)];
    const int k = f % kFrames;
    watch::Segment& w = path->seg[f];
    w.frame = (uint8_t)f;
    w.eased = fs[f].eased;
    w.down = rear && o->named && f >= lower;
    w.from_us = ms * 1000;
    w.to_us = (ms += (uint32_t)fs[f].dur * KILO_TICK_MS) * 1000;
    w.end_us = (ms += (uint32_t)fs[f].hold * KILO_TICK_MS) * 1000;
    w.support = q.support[k];
    w.wide = q.wide[k];
    for (int c = 0; c < 4; c++) w.room[c / 2][c % 2] = q.room[k][c];
    int16_t pitch = q.pitch[k], roll = q.roll[k], kp = q.knot_pitch[k], kr = q.knot_roll[k];
    uint8_t u = q.knot_u[k];
    if (own) {
      // (POSE carried at most 30 deg once: the stand's keys have the path's instead)
      pitch = stand > 30 && abs(fs[f].pitch) == 30 * 16 ? a16((real)-stand) : fs[f].pitch;
      roll = fs[f].roll;
      if (said[0].modelled & 2) {  // (a loop played out: its frames are not the trick's one to one)
        u = 0;
        if (n == modelled && said[(size_t)f].bent) {
          const PathFrame& x = said[(size_t)f];
          u = (uint8_t)planner::round_i((real)x.knot_u * 255), kp = a16((real)x.knot_pitch), kr = a16((real)x.knot_roll);
        }
      }
    }
    w.at[watch::kPitch] = pitch;
    w.at[watch::kRoll] = roll;
    w.knot_u[0] = w.knot_u[1] = u;
    w.knot[watch::kPitch] = kp;
    w.knot[watch::kRoll] = kr;
    frames[f] = {fs[f].first - o->base_tick, fs[f].last - o->base_tick, pitch / 16.0, roll / 16.0, w.support};
  }
  if (rear) {  // from the crouch on, until he stands up at the end
    path->watch_from_us = path->seg[std::min(1, n - 1)].from_us;
    if (n > 1 && !path->cut) path->watch_until_us = path->seg[n - 1].from_us;
  }
  o->n = n;
  return path;
}

}  // namespace recording
}  // namespace kilo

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
