#include "learn/walk_error.h"
#include <map>

namespace kilo {
namespace learn {

bool walk_error(const planner::BodyModel& m, const std::vector<WalkReading>& walk, WalkError* out) {
  if (walk.size() < (size_t)m.walk.error_min_samples) return false;
  Values pitch, roll, corr_pitch, corr_roll;
  for (const WalkReading& w : walk)
    pitch.push_back(w.pitch - w.ref_pitch), roll.push_back(w.roll - w.ref_roll), corr_pitch.push_back(w.corr_pitch), corr_roll.push_back(w.corr_roll);
  *out = {};
  out->samples = (int)walk.size();
  out->offset_pitch = mean(pitch), out->offset_roll = mean(roll);
  out->corr_pitch = mean(corr_pitch), out->corr_roll = mean(corr_roll);
  for (size_t i = 0; i < walk.size(); i++) out->spike = fmax(out->spike, fmax(fabs(pitch[i] - out->offset_pitch), fabs(roll[i] - out->offset_roll)));
  const Likest l = walk_lag(m, walk, -m.walk.error_lag_max_ticks, m.walk.error_lag_max_ticks);
  out->lag_ms = (l.at - m.walk.error_lag_max_ticks) * KILO_TICK_MS, out->corr = l.corr;
  return true;
}

Likest walk_lag(const planner::BodyModel& m, const std::vector<WalkReading>& walk, int lo, int hi) {
  std::map<int64_t, double> predicted;
  Values seen, all;
  for (const WalkReading& w : walk) predicted[w.tick] = w.ref_roll, seen.push_back(w.roll), all.push_back(w.ref_roll);
  if (walk.size() < (size_t)m.walk.error_min_samples || sd(all) < m.walk.error_swing_min_deg) return {};
  std::vector<Values> said;
  for (int k = lo; k <= hi; k++) {
    said.emplace_back();
    for (const WalkReading& w : walk) {
      const auto p = predicted.find(w.tick - k);
      said.back().push_back(p == predicted.end() ? NAN : p->second);
    }
  }
  return likest(said, seen, 0, seen.size());
}

}  // namespace learn
}  // namespace kilo
