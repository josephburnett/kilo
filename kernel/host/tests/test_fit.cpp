// The model judged and fitted by the dynamics (learn/fit.h), on runs the dynamics made of a body with known numbers: the
// score is of what counts, the fit gets the numbers back, each part's best is near them.
#include "learn/fit.h"
#include <string.h>
#include <map>
#include <string>
#include "tests/check.h"

using namespace kilo::learn;
using kilo::engine::stance_joints;
using kilo::planner::BodyModel;

namespace {

bool near(double a, double b, double by = 1e-9) { return fabs(a - b) <= by; }

int place(const std::string& name) {
  const Param* all;
  const int n = params(&all);
  for (int i = 0; i < n; i++)
    if (name == all[i].name) return i;
  return -1;
}

// Standing, he sways: every leg's shoulder a few degrees to and fro, the left side's knees against the right's.
Played sway(uint32_t boot, const BodyModel& truth, double phase) {
  Played p;
  p.boot = boot;
  const auto home = stance_joints(truth, truth.stance_height(KILO_GAIT_STANCE_H_256));
  kilo::engine::set_joints(home, &p.start);
  for (int i = 0; i < 400; i++) {
    kilo::sim::Row r;
    std::copy(std::begin(home.a), std::end(home.a), r.a);
    const double a = 5 * sin(2 * kPi * i / 60 + phase), b = 4 * sin(2 * kPi * i / 45);
    for (int leg = 0; leg < 4; leg++) r.a[3 + leg] += a, r.a[7 + leg] += leg == 0 || leg == 3 ? b : -b;
    p.sent.push_back(r);
  }
  p.read = replay(p, truth);
  return p;
}

// The dynamics start from Kilo at a moment, on his feet or lying, and say where they have him as one.
void test_a_moment_in_and_a_moment_out() {
  using namespace kilo;
  const BodyModel m;
  state::Moment stand;
  engine::set_joints(stance_joints(m, m.stance_height(KILO_GAIT_STANCE_H_256)), &stand);
  for (const auto& [pitch, roll] : {std::pair<int, int>{0, 0}, {20, -30}, {5, -90}, {-179, 177}, {172, -176}}) {
    state::Moment at = stand;
    at.at[state::kPitch] = (int16_t)(pitch * 16), at.at[state::kRoll] = (int16_t)(roll * 16);
    sim::Ask ask;
    planner::real R[3][3];
    ask.from(m, at, R);
    const sim::World w(sim::Params(m, true), ask.start, 0, ask.R0);
    const state::Moment is = w.moment();
    CHECK(memcmp(is.joint, at.joint, sizeof is.joint) == 0);
    // (the dynamics' own reading is not reflected upside down: compared as the way up)
    engine::Rest a, b;
    engine::orientation_of(pitch, roll, &a);
    engine::orientation_of((planner::real)is.at[state::kPitch] / 16, (planner::real)is.at[state::kRoll] / 16, &b);
    double same = 0;
    for (int i = 0; i < 3; i++) same += a.R[2][i] * b.R[2][i];
    CHECKF(same > cos(1.0 * kPi / 180), "%d %d: %f deg off", pitch, roll, acos(same) * 180 / kPi);
  }
  sim::Ask ask;
  planner::real R[3][3];
  ask.from(m, stand, R);
  sim::World w(sim::Params(m), ask.start);
  w.sent.push_back(w.start());
  for (int i = 0; i < 50 * sim::World::kTickSteps; i++) w.step();
  const state::Moment is = w.moment();
  CHECK(is.support == 0xF && memcmp(is.joint, stand.joint, sizeof is.joint) == 0);
  CHECKF(fabs(is.at[state::kPitch] / 16.0 - m.imu_pitch_deg) < 1 && fabs(is.at[state::kRoll] / 16.0 - m.imu_roll_deg) < 1, "%d %d", is.at[1], is.at[0]);
}

void test_what_counts_and_how_far_off_it_is() {
  Attitudes read(100, {2, -1}), predicted(100, {1, -1});
  read[60] = {25, 0};            // a hand: not a pose the model is for
  read[61] = {NAN, NAN};         // nothing read
  predicted[62] = {NAN, NAN};    // a fall that was none
  const Attitudes r = residuals(read, predicted);
  CHECK(r.size() == 100 - 25 - 2);
  CHECK(r[0].pitch == 1 && r[0].roll == 0 && r[62 - 25 - 2].pitch == 30 && r[62 - 25 - 2].roll == 30);
  const Score s = score(Attitudes{{3, 0}, {5, 0}});
  CHECK(s.n == 2 && near(s.bias[0], 4) && near(s.shape[0], 1) && near(s.rms[0], sqrt(17)) && s.rms[1] == 0);
  CHECK(score(Attitudes()).n == 0);
  // the reading goes 1 deg either way of its own mean: a prediction a deg off all along tells no more than that mean
  Attitudes rocks(100), ahead(100);
  for (int i = 0; i < 100; i++) rocks[(size_t)i] = {i % 2 ? 4.0 : 2.0, 0}, ahead[(size_t)i] = {i % 2 ? 5.0 : 3.0, 0};
  const Score mean = score(rocks, ahead, 20), exact = score(rocks, rocks, 20), both = total({mean, exact});
  CHECK(near(mean.swing[0], sqrt(1 - 1 / (75.0 * 75.0))) && fabs(mean.told(0)) < 1e-3 && exact.told(0) == 1 && isnan(exact.told(1)));
  CHECK(near(both.swing[0], mean.swing[0]) && fabs(both.told(0) - 0.5) < 1e-3);
  const Score two = total({s, score(Attitudes{{1, 2}, {1, 2}})});  // over all four readings
  CHECK(two.n == 4 && near(two.bias[0], 2.5) && near(two.bias[1], 1) && near(two.rms[0], 3) && near(two.shape[0], sqrt(9 - 6.25)));
}

void test_the_numbers_by_name() {
  const Param* all;
  const int n = params(&all);
  BodyModel m;
  for (int i = 0; i < n; i++) {
    CHECKF(all[i].step > 0 && all[i].least < all[i].most, "%s", all[i].name);
    const double v = value_of(m, i) + all[i].step;
    BodyModel other = m;
    set_value(&other, i, v);
    CHECKF(near(value_of(other, i), v), "%s: %f, not %f", all[i].name, value_of(other, i), v);
    for (int k = 0; k < n; k++) {  // ... and no other number (the twist is of the legs' lengths)
      const bool lengths = (i == place("twist") || (i >= place("dz_lf") && i <= place("dz_lb"))) &&
                           (k == place("twist") || (k >= place("dz_lf") && k <= place("dz_lb")));
      if (k != i && !lengths) CHECKF(value_of(other, k) == value_of(m, k), "%s moved %s", all[i].name, all[k].name);
    }
  }
  CHECK(place("com_x") == 0 && place("nothing") == -1);
}

void test_the_fit_finds_what_was_planted() {
  BodyModel m, truth;
  const std::vector<int> numbers = {place("imu_pitch"), place("com_x"), place("lag")};
  const double planted[3] = {value_of(m, numbers[0]) + 1, value_of(m, numbers[1]) - 4, value_of(m, numbers[2]) + 15};
  for (int i = 0; i < 3; i++) set_value(&truth, numbers[(size_t)i], planted[i]);
  Evaluator e(2);
  for (uint32_t b = 0; b < 3; b++) e.runs.push_back(sway(30 + b, truth, b));
  int rounds = 0;
  double last = INFINITY;
  const Fitted f = fit(e, m, numbers, 10, [&](int, double cost, double, const Values& v) {
    rounds++;
    CHECK(cost < last && v.size() == 3);
    last = cost;
  });
  CHECK(rounds > 0 && f.cost < f.cost0 * 1e-3);
  CHECKF(near(f.values[0], planted[0], 0.05), "%f, not %f", f.values[0], planted[0]);
  CHECKF(near(f.values[1], planted[1], 0.3), "%f, not %f", f.values[1], planted[1]);
  CHECKF(near(f.values[2], planted[2], 3), "%f, not %f", f.values[2], planted[2]);
  // each boot, and each block of a run, has its best near it
  const Values at = {planted[0] - 0.2, planted[0] - 0.1, planted[0], planted[0] + 0.1, planted[0] + 0.2};
  const Known boots = by_boots(e, truth, numbers[0], at), blocks = by_blocks(e, truth, numbers[0]);
  CHECK(boots.parts.size() == 3 && boots.parts[0].part == 30 && near(boots.middle, planted[0], 0.02));
  CHECK(blocks.parts.size() == 3 && near(blocks.middle, planted[0], 0.02));
  // tried far from it, a boot's own best is outside what the values tell of
  CHECK(by_boots(e, truth, numbers[0], {planted[0] + 5, planted[0] + 5.1, planted[0] + 5.2}).parts.empty());
}

void test_another_number_and_the_shared_give() {
  CHECK(differs(1, 2, 0.4) && !differs(1, 1.5, 0.4) && !differs(1, 2, NAN) && !differs(1, 2, 0));
  double sag = 4, give[4] = {1.5, 1.5, 1, 1};
  share_give(&sag, give);
  CHECK(sag == 5 && give[0] == 1.2 && give[3] == 0.8);
}

void test_which_side_a_turn_moves_the_mass() {
  std::vector<int> side;
  Values left, noise;
  uint32_t seed = 1;
  for (int pair = 0; pair < 3; pair++)
    for (int s : {1, -1})
      for (int i = 0; i < 25; i++) {
        const double n = ((seed = seed * 1664525u + 1013904223u) >> 16) / 65536.0 * 0.04 - 0.02;
        side.push_back(s);
        left.push_back(i < 8 ? 5 : 0.4 + 0.05 * s + n);  // (the turn itself is not read)
        noise.push_back(0.4 + n);
      }
  const Swing s = swing(side, left);
  CHECKF(s.pairs == 3 && s.sign == 1 && near(s.diff, 0.1, 0.02), "%d %d %f +- %f", s.pairs, s.sign, s.diff, s.pm);
  CHECK(swing(side, noise).sign == 0);
  CHECK(swing(std::vector<int>(100, 1), Values(100, 1.0)).pairs == 0);
}

}  // namespace

int main() {
  test_a_moment_in_and_a_moment_out();
  test_what_counts_and_how_far_off_it_is();
  test_the_numbers_by_name();
  test_the_fit_finds_what_was_planted();
  test_another_number_and_the_shared_give();
  test_which_side_a_turn_moves_the_mass();
  return report("fit");
}
