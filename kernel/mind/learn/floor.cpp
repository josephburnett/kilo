#include "learn/floor.h"
#include <algorithm>
#include "engine/posture.h"
#include "learn/numbers.h"
#include "state/view.h"
#include "util/seeded_random.h"

namespace kilo {
namespace learn {

namespace {

// What a rule leaves of each reading in `of` (all: of every one), mm, + further.
Values left_by(const state::Body& body, const std::vector<FloorHeard>& heard, const FloorRule& rule, const std::vector<int>* count = nullptr) {
  Values out;
  for (const FloorHeard& h : heard)
    for (int k = count == nullptr ? 1 : (*count)[(size_t)h.look]; k > 0; k--) out.push_back(h.mm - state::floor_reads(body, h.down, h.high, rule.answer, rule.late));
  return out;
}

double mean_abs(const Values& v) {
  double sum = 0;
  for (const double x : v) sum += fabs(x);
  return v.empty() ? NAN : sum / (double)v.size();
}

// The rule that leaves least, the answering part looked for over [loops.floor] answer_deg (held: at this one only).
FloorRule best(const state::Body& body, const std::vector<FloorHeard>& heard, const std::vector<int>* count, const double* held, double* left) {
  const auto& n = numbers().loops.floor;
  FloorRule at;
  double least = INFINITY;
  const double from = held != nullptr ? *held : n.answer_deg[0], to = held != nullptr ? *held : n.answer_deg[1];
  for (double a = from; a <= to + 1e-9; a += n.answer_deg[2] > 0 ? n.answer_deg[2] : 1) {
    // (the late part that leaves least for this answering part is the middle of what it leaves with none)
    const double late = median(left_by(body, heard, {a, 0}, count));
    const double l = mean_abs(left_by(body, heard, {a, late}, count));
    if (l < least) least = l, at = {a, late};
  }
  if (left != nullptr) *left = least;
  return at;
}

struct Looked {
  FloorHeard at;
  bool counts;  // it read what a floor can
};

// How flat the floor still answered, degrees below level. A floor that is silent to a beam is silent to the flatter ones:
// going from the steepest look to the flattest, what answers after as many silent readings as it takes to say a floor's
// echo ([loops.floor] readings_min) is another thing that happens to read as far as a floor could.
double floor_ends(std::vector<Looked> looked) {
  std::sort(looked.begin(), looked.end(), [](const Looked& a, const Looked& b) { return a.at.down > b.at.down; });
  double flattest = INFINITY;
  int silent = 0;
  for (const Looked& l : looked) {
    if (l.counts) flattest = l.at.down, silent = 0;
    else if (flattest < INFINITY && ++silent >= numbers().loops.floor.readings_min) break;
  }
  return flattest;
}

}  // namespace

FloorSeen floor_seen(const Gathered& g) {
  const auto& n = numbers().loops.floor;
  const state::Body& body = g.body;
  FloorSeen seen;
  state::Moment stand;
  engine::posture_moment(KILO_POSTURE_STAND, &stand);
  const double stand_pitch = stand.at[state::kPitch] / 16.0, stand_roll = stand.at[state::kRoll] / 16.0;
  const double floor_tilt = body.numbers.model.sensor.ultrasonic_floor_tilt_deg, cone = body.numbers.model.sensor.ultrasonic_cone_deg;
  std::vector<Looked> looked;
  size_t leg = 0;  // the first of the legs' readings after the one at hand
  for (const Sounded& s : g.sounded) {
    // standing: the board put his legs out as the standing posture has them, at the JOINTS before and at the one after
    // (the board moves him from one posture to another by itself, and says the new one from the start), no stream of
    // keys had them, and his attitude is that posture's
    while (leg < g.legs.size() && g.legs[leg].at_us <= s.at_us) leg++;
    if (leg == 0 || leg >= g.legs.size() || g.legs[leg - 1].off_stand > n.level_deg || g.legs[leg].off_stand > n.level_deg) continue;
    if (!s.held || s.stream || fabs(s.pitch - stand_pitch) > n.level_deg || fabs(s.roll - stand_roll) > n.level_deg) continue;
    const state::Beam beam = state::beam_of(body, s.pitch, s.roll, {s.pan, s.tilt});
    if (!(beam.down > floor_tilt)) continue;
    const double high = beam.rise + s.height;
    const double sin_rim = sin(radians(std::min(beam.down + cone, 90.0))), sin_axis = sin(radians(std::min(beam.down, 90.0)));
    looked.push_back({{(double)s.at_us, s.mm, beam.down, high}, s.mm > 0 && s.mm >= n.band[0] * high / sin_rim && s.mm <= n.band[1] * high / sin_axis});
  }
  seen.looked = (int)looked.size();
  const double flattest = floor_ends(looked);
  double last_us = -1e18;
  for (const Looked& l : looked) {
    if (!l.counts || l.at.down < flattest) continue;
    if (l.at.at_us - last_us > n.gap_s * 1e6) seen.looks++;
    last_us = l.at.at_us;
    seen.heard.push_back(l.at), seen.heard.back().look = seen.looks - 1;
  }
  // (how steeply the beam looked over all but band_pct of them at each end: a few readings of the room beyond, taken
  // with a flat beam, do not make the look a wide one)
  Values downs;
  for (const FloorHeard& h : seen.heard) downs.push_back(h.down);
  seen.down_lo = percentile(downs, n.band_pct / 100), seen.down_hi = percentile(downs, 1 - n.band_pct / 100);
  return seen;
}

FloorFit floor_fit(const state::Body& body, const FloorSeen& seen) {
  const auto& n = numbers().loops.floor;
  FloorFit f;
  f.is = FloorRule::of(body.numbers), f.sd = {NAN, NAN};
  if ((int)seen.heard.size() < n.readings_min) return f;
  f.any = true;
  f.told_answer = seen.down_hi - seen.down_lo >= n.span_min_deg;
  const double model = f.is.answer;
  const double* held = f.told_answer ? nullptr : &model;
  f.is = best(body, seen.heard, nullptr, held, &f.left_mm);
  f.left_model_mm = mean_abs(left_by(body, seen.heard, FloorRule::of(body.numbers)));
  const Values left = left_by(body, seen.heard, f.is);
  f.under = -percentile(left, n.band_pct / 100), f.over = percentile(left, 1 - n.band_pct / 100);
  if (seen.looks >= 3) {
    SeededRandom chance(1);
    Values answers, lates;
    for (int i = 0; i < n.draws; i++) {
      std::vector<int> count((size_t)seen.looks, 0);
      for (int k = 0; k < seen.looks; k++) count[(size_t)(chance.random() * seen.looks)]++;
      const FloorRule r = best(body, seen.heard, &count, held, nullptr);
      answers.push_back(r.answer), lates.push_back(r.late);
    }
    f.sd.late = spread_of_draws(lates);
    if (f.told_answer) {
      f.sd.answer = spread_of_draws(answers);
      const double ma = mean(answers), ml = mean(lates);
      double aa = 0, ll = 0, al = 0;
      for (size_t i = 0; i < answers.size(); i++) aa += (answers[i] - ma) * (answers[i] - ma), ll += (lates[i] - ml) * (lates[i] - ml), al += (answers[i] - ma) * (lates[i] - ml);
      f.tied = aa > 0 && ll > 0 ? al / sqrt(aa * ll) : NAN;
    }
  }
  return f;
}

double floor_leaves(const state::Body& body, const FloorSeen& seen, const FloorRule& rule) { return mean_abs(left_by(body, seen.heard, rule)); }

}  // namespace learn
}  // namespace kilo
