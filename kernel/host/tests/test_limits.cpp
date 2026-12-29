// What he may be asked, by what he has been shown to do (limits/limits.h): the judge on evidence stated here, and a
// move put to it by the Mind: played whatever is expected of it, and the CHECK and VERDICT that say what and on what.
#include <cstring>
#include <vector>
#include "engine/walker.h"
#include "limits/limits.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "tests/records.h"

using namespace kilo;
using namespace kilo::limits;
using engine::kLoadLevels;
using engine::real;

namespace {

constexpr uint8_t kFront = KILO_SERVO_GROUP_FRONT_SHOULDER, kHind = KILO_SERVO_GROUP_HIND_SHOULDER;
constexpr real kStep = (real)0.25;

// `s` seconds past each of the first n levels.
LoadRow row(uint8_t group, bool gave, uint16_t plays, int n, double s) {
  LoadRow r = {"a move", group, (uint8_t)(gave ? 1 : 0), plays, 1, 1, {}};
  for (int l = 0; l < n; l++) r.past_cs[l] = (uint16_t)(s * 100 + 0.5);
  return r;
}
engine::ServoLoad asks(uint8_t group, int n, double s) {
  engine::ServoLoad a;
  for (int l = 0; l < n; l++) a.past_s[group][l] = (real)s;
  return a;
}
Evidence of(const std::vector<LoadRow>& rows) { return Evidence{rows.data(), (uint32_t)rows.size(), nullptr, 0}; }
int says(const std::vector<LoadRow>& rows, const engine::ServoLoad& a) { return load(of(rows), a, kStep).says; }

void test_a_load_against_the_plays() {
  const std::vector<LoadRow> held = {row(kHind, false, 3, 4, 2.0)};
  CHECK(says(held, engine::ServoLoad()) == KILO_LIMIT_SAYS_NONE);  // under the first level: nothing to judge
  CHECK(says(held, asks(kHind, 4, 2.0)) == KILO_LIMIT_SAYS_HELD && load(of(held), asks(kHind, 4, 2.0), kStep).held == 3);
  CHECK(says(held, asks(kHind, 3, 1.0)) == KILO_LIMIT_SAYS_HELD);
  // a step: a level heavier, as long and a quarter of a second more; no further either way
  CHECK(says(held, asks(kHind, 5, 2.2)) == KILO_LIMIT_SAYS_PROBE);
  CHECK(says(held, asks(kHind, 6, 1.0)) == KILO_LIMIT_SAYS_UNTRIED);
  const Verdict far = load(of(held), asks(kHind, 4, 3.0), kStep);
  CHECKF(far.says == KILO_LIMIT_SAYS_UNTRIED && far.expects() == KILO_MOVE_EXPECTS_PROBE && far.group == kHind && far.asks_s == 3, "%d", (int)far.says);
  // the probe held: its row moves the limit, and what was a step too far is one now
  std::vector<LoadRow> next = held;
  next.push_back(row(kHind, false, 1, 5, 2.2));
  CHECK(says(next, asks(kHind, 5, 2.2)) == KILO_LIMIT_SAYS_HELD && says(next, asks(kHind, 6, 1.0)) == KILO_LIMIT_SAYS_PROBE);
  // what another group held is a step for this one; nothing recorded: a step past nothing
  CHECK(says(held, asks(kFront, 4, 2.0)) == KILO_LIMIT_SAYS_PROBE && says(held, asks(kFront, 5, 2.0)) == KILO_LIMIT_SAYS_UNTRIED);
  CHECK(says({}, asks(kHind, 1, 0.2)) == KILO_LIMIT_SAYS_PROBE && says({}, asks(kHind, 2, 1.0)) == KILO_LIMIT_SAYS_UNTRIED);
  // two groups: the worse one's
  engine::ServoLoad both = asks(kHind, 4, 2.0);
  both.add(asks(kFront, 6, 3.0), 1);
  const Verdict w = load(of(held), both, kStep);
  CHECK(w.says == KILO_LIMIT_SAYS_UNTRIED && w.group == kFront);
}

void test_a_load_that_gave() {
  // gave as often as held, or oftener: it fails, there and at anything more, a step or not
  std::vector<LoadRow> rows = {row(kHind, false, 2, 4, 2.0), row(kHind, true, 2, 5, 2.0)};
  CHECK(says(rows, asks(kHind, 5, 2.0)) == KILO_LIMIT_SAYS_FAILS && says(rows, asks(kHind, 6, 3.0)) == KILO_LIMIT_SAYS_FAILS);
  CHECK(says(rows, asks(kHind, 4, 2.0)) == KILO_LIMIT_SAYS_HELD);
  // more plays held as much: it was not the load, for this move or a heavier one
  rows.push_back(row(kHind, false, 3, 5, 2.0));
  const Verdict v = load(of(rows), asks(kHind, 5, 2.0), kStep);
  CHECK(v.says == KILO_LIMIT_SAYS_HELD && v.held == 3 && v.gave == 0);
  CHECK(says(rows, asks(kHind, 6, 2.0)) == KILO_LIMIT_SAYS_PROBE);
}

void test_balance_by_the_plays() {
  constexpr uint8_t kStand = KILO_POSTURE_STAND, kSit = KILO_POSTURE_SIT;
  const BalanceRow rows[] = {{"hi", kStand, 1, 4, 2, 1}, {"kick", kStand, 2, 1, 0, 1}, {"come_here", kSit, 1, 0, 3, 0}, {"come_here", kStand, 1, 2, 0, 0}};
  const Evidence e = {nullptr, 0, rows, 4};
  const auto says = [&](const char* move, uint16_t design, bool tips = false, bool corner = false) {
    return (int)balance(e, move, design, kStand, tips, corner).says;
  };
  // a stop by the watch failed as a fall did
  CHECK(says("hi", 1) == KILO_LIMIT_SAYS_HELD && balance(e, "hi", 1, kStand, false, false).gave == 3);
  const Verdict sitting = balance(e, "come_here", 1, kSit, false, false);
  CHECK(sitting.says == KILO_LIMIT_SAYS_FAILS && sitting.held == 0 && sitting.gave == 3);
  // from another posture it is another thing; not known from which: all of it together
  CHECK(says("come_here", 1) == KILO_LIMIT_SAYS_HELD && balance(e, "hi", 1, kSit, false, false).says == KILO_LIMIT_SAYS_PROBE);
  CHECK(balance(e, "come_here", 1, kAnyPosture, false, false).says == KILO_LIMIT_SAYS_FAILS);
  CHECK(says("hi", 1, true) == KILO_LIMIT_SAYS_HELD);  // he has been seen to hold what the model says tips him
  CHECK(says("kick", 2) == KILO_LIMIT_SAYS_FAILS);
  // another design, or no play of it on this body: a probe, but where the model itself says he tips
  CHECK(says("kick", 1) == KILO_LIMIT_SAYS_PROBE && says("kick", 3) == KILO_LIMIT_SAYS_PROBE && says("dig", 1) == KILO_LIMIT_SAYS_PROBE);
  CHECK(says("dig", 1, true, true) == KILO_LIMIT_SAYS_PROBE && says("dig", 1, true, false) == KILO_LIMIT_SAYS_NONE);
  CHECK(says("a move of no name", 0) == KILO_LIMIT_SAYS_NONE);
}

// A trick asked of a Mind with this evidence, to its end; its VERDICT.
struct Asked {
  tricks::PlayResult result;
  kilo_rec_verdict_t verdict = {};
  kilo_rec_check_t check = {};
  bool played() const { return result.check.refused == KILO_MOVE_CHECK_NONE && result.state == tricks::PlayState::Done; }
};
Asked ask(const char* move, const Evidence& e) {
  MindConfig c = MindRig::remote_cfg();
  c.limits = e;
  MindRig r(c);
  r.attach_recorder();
  r.start();
  r.key(0x02, 40);  // B6: standing
  r.run_ms(200);
  CHECK(r.mind.laptop_trick(move) == nullptr);
  for (int i = 0; i < 6000 && (i < 50 || r.mind.player().busy() || r.mind.remote().busy()); i++) r.run_ms(10);
  r.run_ms(200);
  Asked a = {r.mind.player().result()};
  const std::vector<Rec> rs = r.records();
  for (size_t i = 0; i < rs.size(); i++) {
    if (rs[i].kind == KILO_WALK_RECORD_CHECK) a.check = fields<kilo_rec_check_t>(rs[i]);  // (the last play's)
    if (rs[i].kind == KILO_WALK_RECORD_VERDICT && texts(rs[i], sizeof(kilo_rec_verdict_t)).at(0) == move)
      a.verdict = fields<kilo_rec_verdict_t>(rs[i]);
  }
  return a;
}

void test_the_mind_plays_whatever_is_expected() {
  // hands up: his weight on the hind shoulders for seconds
  const LoadRow all = row(kHind, false, 5, kLoadLevels, 60), other = row(kFront, false, 5, kLoadLevels, 60);
  const LoadRow gave = row(kHind, true, 1, 1, 0.1);
  const BalanceRow held[] = {{"hands_up", KILO_POSTURE_STAND, tricks::move_design("hands_up"), 4, 0, 0}};
  Asked a = ask("hands_up", Evidence{&all, 1, held, 1});
  CHECKF(a.played() && a.check.expects == KILO_MOVE_EXPECTS_HOLDS && a.verdict.limit == KILO_LIMIT_SAYS_HELD && a.verdict.limit_held == 5,
         "refused %d limit %d", (int)a.result.check.refused, (int)a.verdict.limit);
  // his servos have been shown to hold it, but on this body and of this design he has not played it: a probe
  a = ask("hands_up", Evidence{&all, 1, nullptr, 0});
  CHECKF(a.played() && a.check.expects == KILO_MOVE_EXPECTS_PROBE && a.verdict.limit == KILO_LIMIT_SAYS_PROBE && a.verdict.limit_asks == 0,
         "refused %d limit %d", (int)a.result.check.refused, (int)a.verdict.limit);
  a = ask("hands_up", Evidence{&other, 1, held, 1});
  CHECKF(a.played() && a.check.expects == KILO_MOVE_EXPECTS_PROBE && a.verdict.limit == KILO_LIMIT_SAYS_PROBE && a.verdict.limit_group == kHind &&
             a.verdict.limit_asks > 100, "refused %d limit %d", (int)a.result.check.refused, (int)a.verdict.limit);
  a = ask("hands_up", Evidence{nullptr, 0, nullptr, 0});
  CHECK(a.played() && a.check.expects == KILO_MOVE_EXPECTS_PROBE && a.verdict.limit == KILO_LIMIT_SAYS_UNTRIED && a.verdict.limit_level > 0);
  a = ask("hands_up", Evidence{&gave, 1, nullptr, 0});
  CHECK(a.played() && a.check.expects == KILO_MOVE_EXPECTS_FAILS && a.verdict.limit == KILO_LIMIT_SAYS_FAILS && a.verdict.limit_gave == 1);
  // he fell in it more often than not: he is expected to again, and may try again
  const BalanceRow fell = {"table", KILO_POSTURE_STAND, tricks::move_design("table"), 1, 0, 2};
  a = ask("table", Evidence{&all, 1, &fell, 1});
  CHECK(a.played() && a.check.expects == KILO_MOVE_EXPECTS_FAILS && a.verdict.limit == KILO_LIMIT_SAYS_FAILS && a.verdict.limit_gave == 2);
}

}  // namespace

int main() {
  return run_cases("test_limits", {
      CASE(test_a_load_against_the_plays),
      CASE(test_a_load_that_gave),
      CASE(test_balance_by_the_plays),
      CASE(test_the_mind_plays_whatever_is_expected),
  });
}
