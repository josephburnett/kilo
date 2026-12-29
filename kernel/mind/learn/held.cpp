#include "learn/held.h"
#include "learn/numbers.h"
#include <algorithm>
#include <map>
#include "engine/posture.h"
#include "perception/stillness.h"
#include "proto/kilo_names.h"
#include "util/angle.h"

namespace kilo {
namespace learn {

using namespace recording;

namespace {
constexpr int64_t kBeforeUs = 200000, kAfterUs = 1000000;  // a move has him from this long before it to this long after
constexpr int64_t kGapUs = 200000;                         // a hold ends where readings are missing for this long
constexpr int64_t kWalkEndUs = 300000;                     // a walk's last strides are its stop
constexpr double kArriveS = 0.3;                           // a frame counts as held this long after its last key
constexpr int kRangeA16 = 480;                             // POSE carries its attitude within +-30 deg
constexpr double kA16 = 1 / 16.0;

int64_t us(double s) { return (int64_t)(s * 1e6); }

struct Label {
  std::string pose, kind;
  uint8_t posture = 0xFF;  // enum posture; 0xFF: none
  bool operator==(const Label& o) const { return pose == o.pose && kind == o.kind; }
};
struct Busy {
  int64_t from, to;
};
}  // namespace

namespace {
constexpr struct {
  int row, roll, pitch, until;
} kOldPostures[] = KILO_OLD_POSTURES_INIT;
}  // namespace

BoardPostures::BoardPostures(const Recording& r) {
  for (const auto& h : r.of<kilo_hello_t>(KILO_WALK_RECORD_RX, KILO_MSG_HELLO)) spoke_.push_back({h.t_us, h.v.proto_major * 100 + h.v.proto_minor});
}

bool BoardPostures::attitude(int64_t t_us, uint8_t posture, double* pitch, double* roll) const {
  int proto = spoke_.empty() ? 0 : spoke_.front().second;
  for (const auto& s : spoke_)
    if (s.first <= t_us) proto = s.second;
  for (const auto& was : kOldPostures)
    if (proto != 0 && proto < was.until && engine::posture_row(posture) == was.row) {
      *pitch = was.pitch * kA16, *roll = was.roll * kA16;
      return true;
    }
  planner::real p = 0, r = 0;
  if (!engine::posture_attitude(posture, &p, &r)) return false;
  *pitch = p, *roll = r;
  return true;
}

uint8_t BoardPostures::nearest(int64_t t_us, double nose_up, double roll) const {
  uint8_t best = KILO_POSTURE_STAND;
  double least = 1e9, pitch = 0, right_up = 0;
  for (const uint8_t p : {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST}) {
    if (!attitude(t_us, p, &pitch, &right_up)) continue;
    const PitchRoll<double> off = tilt_off_deg(-nose_up, roll, pitch, right_up);
    const double d = hypot(off.pitch, off.roll);
    if (d < least) least = d, best = p;
  }
  return best;
}

std::vector<Hold> holds_of(const Recording& r) {
  auto tel = r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
  tel.erase(std::remove_if(tel.begin(), tel.end(), [](const auto& t) { return state::sensor_failed(t.v); }), tel.end());  // (a frozen attitude holds nothing)
  const std::vector<Play> all = plays(r);
  const BoardPostures postures(r);
  std::map<int64_t, Label> labels;  // by the reading's time
  std::vector<Busy> busy;
  const auto label = [&](int64_t from, int64_t to, const Label& l) {
    for (const auto& t : tel)
      if (t.t_us >= from && t.t_us <= to) labels[t.t_us] = l;
  };
  for (const Run& run : runs(r)) {
    if (run.begin_us == kNoTime) continue;
    const bool walk = run.kind == KILO_RUN_KIND_WALK;
    const int64_t end = run.end_us != kNoTime ? run.end_us : walk ? r.last_us() : run.begin_us;
    busy.push_back({run.begin_us - kBeforeUs, end + kAfterUs});
    if (walk) {
      std::vector<At<kilo_rec_walk_goal_t>> steps;
      for (const auto& g : r.of<kilo_rec_walk_goal_t>(KILO_WALK_RECORD_WALK_GOAL))
        if (g.v.run == run.id && g.v.step != KILO_WALK_GOAL_STEP_QUEUED) steps.push_back(g);
      for (size_t i = 0; i < steps.size(); i++) {
        std::string way = kilo_walk_direction_name(steps[i].v.direction);
        for (char& c : way) c = (char)tolower(c);
        char speed[16] = "?";
        if (steps[i].v.speed_asked >= 0) snprintf(speed, sizeof speed, "%.0f mm/s", steps[i].v.speed_asked / 10.0);
        label(steps[i].t_us + us(numbers().loops.held.walk_settle_s), (i + 1 < steps.size() ? steps[i + 1].t_us : end) - kWalkEndUs,
              {"walk " + std::string(r.text(*steps[i].item, 0)) + " " + way + " " + speed, "walk"});
      }
      continue;
    }
    const auto play = std::find_if(all.begin(), all.end(), [&](const Play& p) { return p.run == run.id; });
    if (play == all.end() || play->play_us == kNoTime) continue;
    const int64_t stop = play->stop_us != kNoTime ? play->stop_us : play->end_us != kNoTime ? play->end_us : end;
    int32_t at = 0;
    for (const PlayedFrame& f : played_frames(r, *play)) {
      const int64_t from = play->play_us + us((at + f.dur) * (KILO_TICK_MS / 1000.0) + kArriveS);
      at += f.dur + f.hold;
      const int64_t to = std::min(play->play_us + us(at * (KILO_TICK_MS / 1000.0)), stop);
      if (to - from >= us(numbers().loops.held.min_s)) label(from, to, {play->trick + " " + f.name, "frame"});
    }
  }
  for (const Play& p : all)
    if (p.play_us != kNoTime) busy.push_back({p.play_us - kBeforeUs, (p.end_us != kNoTime ? p.end_us : p.play_us) + kAfterUs});

  const auto sets = r.of<kilo_set_posture_t>(KILO_WALK_RECORD_TX, KILO_MSG_SET_POSTURE);
  std::vector<int64_t> changes;
  for (const Busy& b : busy) changes.push_back(b.from), changes.push_back(b.to);
  for (const auto& s : sets) changes.push_back(s.t_us);
  std::sort(changes.begin(), changes.end());
  perception::Stillness still{ModelNumbers()};
  size_t set = 0;
  for (const auto& t : tel) {
    still.on_telemetry((uint64_t)t.t_us, t.v);
    while (set < sets.size() && sets[set].t_us <= t.t_us) set++;
    if (labels.count(t.t_us) || t.v.mode != KILO_MODE_IDLE || !(t.v.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) ||
        !still.still(perception::Still::Held) ||
        std::any_of(busy.begin(), busy.end(), [&](const Busy& b) { return b.from <= t.t_us && t.t_us <= b.to; }))
      continue;
    const auto last = std::upper_bound(changes.begin(), changes.end(), t.t_us);
    if (last != changes.begin() && t.t_us - *(last - 1) < us(numbers().loops.held.settle_s)) continue;
    const uint8_t asked = set > 0 ? sets[set - 1].v.posture : (uint8_t)KILO_POSTURE_LIMP;
    const bool told = asked != KILO_POSTURE_LIMP && asked != KILO_POSTURE_CALIB && asked != KILO_POSTURE_ZERO;
    const uint8_t is = told ? asked : postures.nearest(t.t_us, -t.v.pitch * kA16, t.v.roll * kA16);
    labels[t.t_us] = {std::string(kilo_posture_name(is)) + (told ? "" : " (by attitude)"), "posture", is};
  }

  std::vector<Hold> out;
  std::vector<const At<kilo_telemetry_t>*> now;  // the stretch of one label so far
  const Label* of = nullptr;
  const auto close = [&]() {
    if (of == nullptr || now.empty()) return;
    const double s = (double)(now.back()->t_us - now.front()->t_us) / 1e6;
    if (s < numbers().loops.held.min_s) return;
    Values corr_nose, corr_roll, nose, roll, is_nose, is_roll;
    for (const auto* t : now) {
      const kilo_telemetry_t& v = t->v;
      corr_nose.push_back(-v.corr_pitch * kA16), corr_roll.push_back(v.corr_roll * kA16);
      is_nose.push_back(-v.pitch * kA16), is_roll.push_back(v.roll * kA16);
      if (v.ref_pitch == 0 && v.ref_roll == 0) continue;
      // (a reference at the end of POSE's range is the range's end, not the model's attitude)
      const PitchRoll<int32_t> off = tilt_off_a16(v.pitch, v.roll, v.ref_pitch, v.ref_roll);
      if (abs(v.ref_pitch) < kRangeA16) nose.push_back(-off.pitch * kA16);
      if (abs(v.ref_roll) < kRangeA16) roll.push_back(off.roll * kA16);
    }
    Hold h;
    h.pose = of->pose, h.kind = of->kind, h.t_us = now.front()->t_us, h.s = rounded(s, 2), h.n = (int)now.size();
    const uint8_t nearest = postures.nearest(h.t_us, mean(is_nose), mean(is_roll));
    h.as_asked = of->kind != "posture" || of->pose.rfind(kilo_posture_name(nearest), 0) == 0 ||
                 (of->pose == "STANCE" && nearest == KILO_POSTURE_STAND);
    double pitch = 0, right_up = 0;
    if (of->kind == "posture" && postures.attitude(h.t_us, of->posture, &pitch, &right_up)) h.at_nose_up = -pitch, h.at_roll = right_up;
    h.corr_nose_up = rounded(mean(corr_nose), 3), h.corr_roll = rounded(mean(corr_roll), 3);
    h.nose_up = rounded(mean(is_nose), 3), h.roll = rounded(mean(is_roll), 3);
    h.off_nose_up = rounded(mean(nose), 3), h.off_roll = rounded(mean(roll), 3);
    out.push_back(h);
  };
  int64_t before = INT64_MIN;
  for (const auto& t : tel) {
    const auto l = labels.find(t.t_us);
    const Label* is = l == labels.end() ? nullptr : &l->second;
    const bool same = is == of || (is != nullptr && of != nullptr && *is == *of);
    if (!same || (before != INT64_MIN && t.t_us - before > kGapUs)) {
      close();
      now.clear();
      of = is;
    }
    if (is != nullptr) now.push_back(&t);
    before = t.t_us;
  }
  close();
  return out;
}

Lasting lasting(const Values& v) {
  Lasting l;
  l.mean = mean(v), l.sd = sd(v);
  l.off_zero = v.size() >= (size_t)numbers().loops.held.min_holds && fabs(l.mean) >= numbers().loops.held.min_off_deg &&
               fabs(l.mean) > 2 * l.sd / sqrt((double)v.size());
  return l;
}

}  // namespace learn
}  // namespace kilo
