// What Kilo needs of the live model: his body as he has learned it (protocol/model.toml [model]). Every other
// unit test is built on the frozen model (protocol/frozen_model.toml, kernel/host/Makefile) and tests a
// property of the code on a body that does not change; a true change to the live model breaks none of them.
// A check here that goes red after a model update is a finding about Kilo for the owner (a key that would
// refuse, a walk the board would cut, a stop that overruns its allowance), not a number to retune: the model
// is what the recordings say; what to do about the body is his decision.
//
//   1. every remote key's move is made, none refused (the remote's keys always act);
//   2. every walk level the remote asks stays inside the body: no joint faster than the board's slew, every
//      joint inside its limits, every foot inside POSE's range and the leg's reach, the weight inside three feet;
//   3. the distance guard's stopping allowance covers the planner's quick stop at every speed;
//   4. the self-measurement's poses are safe with the centre of mass anywhere in its bands;
//   5. the state estimate names every posture Kilo was told to hold in the recordings, with room to spare.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "engine/pop.h"
#include "engine/posture.h"
#include "engine/rear.h"
#include "engine/skill.h"
#include "engine/solve.h"
#include "guard/guard.h"
#include "intent/estimate.h"
#include "measure/script.h"
#include "proto/kilo_protocol.h"
#include "remote/keys.h"
#include "remote/remote.h"
#include "tests/check.h"
#include "tests/swaying.h"
#include "util/str.h"

using namespace kilo;
using namespace kilo::engine;

namespace {

const planner::BodyModel kLive;  // the one model as built: protocol/model.toml [model]

// ---- 1. every remote key's move is made ---------------------------------------------------------------------
// The trick keys (remote/keys.h; A1 with the rear-up key on, as Kilo's builds have it), the posture keys'
// moves between standing, sitting and resting, and the get-up (B1) over either side.
void requirement_every_key_move_is_made() {
  static Skills key;
  static Rear rear;
  for (const remote::Key& k : remote::kKeyTable) {
    if (k.kind != remote::Kind::Trick) continue;
    if (str_eq(k.name, "rear_up")) {
      bool made = rear.build(kLive, RearGoal());
      CHECKF(made, "%s: the rear-up is not made: %s", k.grid, rear.why() ? rear.why() : "");
      if (made) {
        // the one rule along the move and every stop's way down
        CHECKF(rear.edge() >= kLive.watch.com_uncertain_mm && rear.drop() <= kLive.change.drop_max_mm && rear.stop_drop() <= kLive.change.drop_max_mm,
               "%s: edge %.1f mm, topple %.1f, a stop's %.1f", k.grid, (double)rear.edge(), (double)rear.drop(),
               (double)rear.stop_drop());
        CHECKF(rear.stand().room_deg >= kLive.tripod_lean_deg, "%s: the balance's room on the stand %.1f deg",
               k.grid, (double)rear.stand().room_deg);
      }
      continue;
    }
    for (uint8_t at : {(uint8_t)KILO_POSTURE_STAND, (uint8_t)KILO_POSTURE_SIT}) {
      PlanState s = key.ask(kLive, k.name, at);
      if (s == PlanState::Planning) s = key.plan(kLive, kAllSteps);
      CHECKF(s == PlanState::Ready, "%s %s from %s: refused: %s", k.grid, k.name,
             at == KILO_POSTURE_STAND ? "standing" : "sitting", key.why() ? key.why() : "");
    }
  }
  const uint8_t postures[] = {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST};
  static PostureMove mv;
  for (uint8_t from : postures)
    for (uint8_t to : postures) {
      if (from == to) continue;
      PostureGoal g;
      g.posture = to;
      CHECKF(mv.build_from(kLive, from, g), "posture %u to %u: no move: %s", (unsigned)from, (unsigned)to,
             mv.why() ? mv.why() : "");
    }
  static Pop pop;
  for (bool left : {false, true}) {
    PopGoal g;
    g.left = left;
    CHECKF(pop.build(kLive, g), "B1 over his %s: no get-up: %s", left ? "left" : "right", pop.why() ? pop.why() : "");
  }
}

// ---- 2. every walk level stays inside the body -------------------------------------------------------------
int bits(unsigned v) {
  int n = 0;
  for (; v; v >>= 1) n += v & 1;
  return n;
}

double joint_step(const TickPlan& a, const TickPlan& b, const planner::BodyModel& m) {
  double worst = 0;
  for (int leg = 0; leg < planner::kLegs; leg++) {
    real a1, a2, b1, b2;
    m.ik(leg, (real)a.xq[leg] / 4, (real)a.zq[leg] / 4, &a1, &a2);
    m.ik(leg, (real)b.xq[leg] / 4, (real)b.zq[leg] / 4, &b1, &b2);
    worst = std::fmax(worst, std::fmax(std::fabs(a1 - b1), std::fabs(a2 - b2)) * 180.0 / M_PI);
  }
  return worst;
}

struct Level {
  double fastest = 0;   // degrees a tick, from 250 ticks on
  double room = 1e9;    // degrees, the least distance of a joint from its limit
  double margin = 1e9;  // mm, on ticks with one foot up, from 250 on
  bool inside = true;   // POSE's range and the leg's reach
};
const int8_t kJointLimits[16][2] = KILO_JOINT_LIMITS_INIT;

Solver g_s(kLive);  // static storage: a solver is a few KB

Level level_walk(const Gait& g, Direction d, real v, real trim, real steer) {
  Solver& s = g_s;
  s.start(g, d, v, 0, -1, steer, 0);
  s.set_trim(trim);
  Level out;
  test::Swaying w(s);
  TickPlan prev = w.plan();
  const planner::BodyModel& m = s.model();
  for (int t = 1; t < 1000; t++) {
    TickPlan p = w.plan();
    if (t > 250) {
      out.fastest = std::fmax(out.fastest, joint_step(prev, p, m));
      if (bits(p.lifting) == 1) out.margin = std::fmin(out.margin, (double)p.margin);
      for (int leg = 0; leg < planner::kLegs; leg++) {
        real x = (real)p.xq[leg] / 4, z = (real)p.zq[leg] / 4, t1, t2;
        if (p.xq[leg] < -480 || p.xq[leg] > 480 || p.zq[leg] < 60 || p.zq[leg] > 440 || !m.reachable(x, z))
          out.inside = false;
        m.ik(leg, x, z, &t1, &t2);
        double sh = -t1 * 180 / M_PI, kn = -(t2 * 180 / M_PI - (leg < 2 ? 90 : -90));
        out.room = std::fmin(out.room, std::fmin(sh - kJointLimits[8 + leg][0], kJointLimits[8 + leg][1] - sh));
        out.room = std::fmin(out.room, std::fmin(kn - kJointLimits[12 + leg][0], kJointLimits[12 + leg][1] - kn));
      }
    }
    prev = p;
  }
  return out;
}

// The remote's five levels of the walk and the crawl, each way, with the heading trim from -0.3 to +0.3 and the
// steer to +-1, once the walk is under way. The board's safety slew is 10 degrees a tick: 10.3 is a tick it cuts
// by a third of a degree (engine/solve.h plans to the slew; the walk at 58 mm/s, as on the floor since boot 19,
// reaches 10.2).
void requirement_every_walk_level_stays_inside_the_body() {
  const real kTrim = (real)-0.23;  // the trim Kilo walks straight with (boot 20; the crawl learned the same)
  for (const char* name : {"walk", "crawl"}) {
    const Gait& g = *find_gait(name);
    for (int sign : {1, -1}) {
      Direction d = sign > 0 ? Direction::Forward : Direction::Back;
      for (int lv = 1; lv <= remote::kSpeedSteps; lv++) {
        real v = (real)(remote::speed_factor(kSpec.loops.levels, g, sign * lv) * (double)default_speed(kLive, g));
        const real trims[] = {(real)-0.3, kTrim, 0, (real)0.3};
        const real steers[] = {(real)0.5, (real)-0.5, 1, -1};
        for (int k = 0; k < 8; k++) {
          real tr = k < 4 ? trims[k] : kTrim, st = k < 4 ? 0 : steers[k - 4];
          Level c = level_walk(g, d, v, tr, st);
          CHECKF(c.fastest <= 10.3, "%s %+d trim %.2f steer %.2f: a joint turned %.2f deg in a tick (the board's "
                 "slew: 10)", name, sign * lv, (double)tr, (double)st, c.fastest);
          CHECKF(c.room >= 0 && c.inside, "%s %+d trim %.2f steer %.2f: a joint %.1f deg inside its limit, inside %d",
                 name, sign * lv, (double)tr, (double)st, c.room, (int)c.inside);
          CHECKF(c.margin >= numbers_of(kLive, g).margin_mm - 1.5, "%s %+d trim %.2f steer %.2f: the weight %.2f mm inside", name,
                 sign * lv, (double)tr, (double)st, c.margin);
        }
      }
    }
  }
}

// ---- 3. the guard stops him in time ----------------------------------------------------------------------
// The quick stop's way in the planner (its support feet's travel from halt() to done()), at several moments of
// the cycle (the worst counts), against the guard's v^2 / 2a (guard/guard.h stop_way_mm); the planned stop's
// for comparison.
void requirement_the_guard_stops_in_time() {
  for (const char* g : {"walk", "trot", "crawl"}) {
    const Gait* pat = find_gait(g);
    const bool trot = str_eq(g, "trot");
    for (double f : {0.4, 1.0, 1.15, 1.25, 1.4}) {  // the remote's +1, 1x, and the tops (the walk's and the
      if (trot ? f == 1.15 : f > 1.15) continue;     // crawl's +5: 1.1 and 1.15; the trot's +4, +5: 1.25, 1.4)
      for (double steer : {0.0, 0.25, 1.0}) {  // straight, and steered (A6 level 1 and 3) at the top speeds
        if (steer != 0 && f < (trot ? 1.25 : 1.15)) continue;
        if (steer > 0.25 && trot) continue;  // the trot's long swing (+4, +5) steers one level
        double v = 0, worst = 0, planned = 0, ticks = 0;
        int period = (int)(timing(kLive, *pat, (real)(default_speed(kLive, *pat) * f)).period_ms / 20);
        for (int quick = 0; quick < 2; quick++)
          for (int at = 0; at < period; at += (quick ? 2 : period)) {
            Solver& p = g_s;
            p.start(*pat, Direction::Forward, (real)(default_speed(kLive, *pat) * f), 0, -1, (real)steer);
            test::Swaying w(p);
            TickPlan prev = w.plan();
            for (int t = 0; t < 250 + at; t++) prev = w.plan();
            v = (double)p.timing().speed_mm_s;
            double moved = 0;
            if (quick) p.halt();
            else p.stop();
            int t = 0;
            for (; t < 1000 && !p.done(); t++) {
              TickPlan cur = w.plan();
              double s = 0;
              int n = 0;
              for (int i = 0; i < planner::kLegs; i++)
                if ((prev.support & cur.support) & (1 << i)) {
                  s += (prev.xq[i] - cur.xq[i]) / 4.0;
                  n++;
                }
              if (n) moved += s / n;
              prev = cur;
            }
            if (!quick) planned = moved;
            else if (moved > worst) worst = moved, ticks = t;
          }
        CHECKF(guard::stop_way_mm(kLive, g, v) >= worst, "%s %.0f mm/s steer %.2f: planner %.1f mm, guard %.1f mm", g, v,
               steer, worst, guard::stop_way_mm(kLive, g, v));
        std::printf("requirements: %-5s %5.1f mm/s steer %.2f: the quick stop %4.1f mm, done in %3.0f ticks (guard "
                    "allows %4.1f); the planned stop %5.1f mm\n", g, v, steer, worst, ticks, guard::stop_way_mm(kLive, g, v),
                    planned);
      }
    }
  }
}

// ---- 4. the self-measurement's poses are safe ---------------------------------------------------------------
planner::BodyModel moved(real dx, real dy, real dz) {
  planner::BodyModel m = kLive;
  real k = m.total_g() / m.body.grams;
  m.body.x += dx * k;
  m.body.y += dy * k;
  m.body.z += dz * k;
  return m;
}

// Every pose of the script (measure/script.h) inside FEET's ranges and the legs' reach; with the centre of mass
// anywhere in its uncertainty bands (+-10 mm fore-aft, +-7 sideways, +-15 up and down) inside the four feet
// with 10 mm to spare, and the worst tilt a tip can give far from the body's fall reflex.
void requirement_the_self_measurement_is_safe() {
  measure::Script s(kLive);
  measure::Pose p;
  bool f;
  uint32_t n = 0;
  int xmin = 99, xmax = -99, zmin = 999, zmax = -1;
  real reach_margin = 1e9, min_four = 1e9, max_tilt = 0;
  const real band[][3] = {{0, 0, 0},     {10, 0, 0},   {-10, 0, 0},    {0, 7, 0},    {0, -7, 0},
                          {10, 7, 15},   {-10, -7, 15}, {10, -7, -15}, {-10, 7, -15}, {-10, -7, 0},
                          {10, 7, 0},    {0, 7, 15},   {0, -7, 15},    {10, -7, 15},  {-10, 7, 15}};
  const int nb = (int)(sizeof band / sizeof band[0]);
  std::vector<planner::BodyModel> ms;
  for (int b = 0; b < nb; b++) ms.push_back(moved(band[b][0], band[b][1], band[b][2]));
  std::vector<uint8_t> prev(nb, 0xF);
  while (s.next(&p, &f)) {
    n++;
    real xs[4], zs[4];
    for (int k = 0; k < 4; k++) {
      xs[k] = p.x[k];
      zs[k] = p.z[k];
      xmin = p.x[k] < xmin ? p.x[k] : xmin;
      xmax = p.x[k] > xmax ? p.x[k] : xmax;
      zmin = p.z[k] < zmin ? p.z[k] : zmin;
      zmax = p.z[k] > zmax ? p.z[k] : zmax;
      real d = std::sqrt(xs[k] * xs[k] + zs[k] * zs[k]);
      reach_margin = std::fmin(reach_margin, std::fmin(kLive.reach_mm() - d, d - kLive.min_reach_mm()));
    }
    for (int b = 0; b < nb; b++) {
      uint8_t sup = 0;
      planner::Attitude a = measure::rigid_rest(ms[b], xs, zs, prev[b], &sup);
      prev[b] = sup;
      max_tilt = std::fmax(max_tilt, std::fmax(std::fabs(a.pitch), std::fabs(a.roll)));
      // the four feet's polygon: where the mass must stay whatever tripod he is on
      min_four = std::fmin(min_four, planner::stability(ms[b], xs, zs, 0xF, a.pitch, a.roll));
    }
  }
  std::printf("requirements: the self-measurement: %u ticks (%.1f s), x %d..%d z %d..%d mm, reach margin %.1f mm, the "
              "mass %.1f mm inside the feet at least, tilt at most %.1f deg (the mass anywhere in its bands)\n",
              n, n * 0.02, xmin, xmax, zmin, zmax, (double)reach_margin, (double)min_four, (double)max_tilt);
  CHECK(n == s.max_ticks() && n * 20 <= 130000);
  CHECKF(xmin >= -60 && xmax <= 60 && zmin >= 30 && zmax <= 95, "x %d..%d z %d..%d", xmin, xmax, zmin, zmax);  // FEET
  CHECKF(reach_margin >= 0.5, "reach margin %.2f mm", (double)reach_margin);
  CHECKF(min_four >= 10, "the mass %.2f mm inside the four feet", (double)min_four);
  CHECKF(max_tilt <= 12, "a tip tilts him %.1f deg", (double)max_tilt);  // caught 5 mm down; the fall reflex is 75
}

// ---- 5. the state estimate knows the postures ---------------------------------------------------------------
// What Kilo's IMU read, still, in each posture he was told to hold: the recordings' means (`python -m kilo.logs
// states` tabulates them), and three times their spread each way.
void requirement_the_estimate_names_his_postures() {
  const ModelNumbers n;
  const intent::Estimator judge(kLive, n);
  const struct {
    intent::Cmd cmd;
    intent::State state;
    double pitch, roll;
  } recorded[] = {{intent::Cmd::Stand, intent::State::Standing, 2.4, 0.2},
                  {intent::Cmd::Sit, intent::State::Sitting, -25.7, 2.1},
                  {intent::Cmd::Rest, intent::State::Resting, 0.7, -1.7}};
  const double spread = n.loops.posture.spreads * n.loops.posture.spread_deg;
  for (const auto& c : recorded)
    for (double dp : {-spread, 0.0, spread})
      for (double dr : {-spread, 0.0, spread}) {
        intent::Answer a = judge.classify((int16_t)std::lround((c.pitch + dp) * 16), (int16_t)std::lround((c.roll + dr) * 16),
                                          c.cmd, intent::State::Unknown);
        CHECKF(a.state == c.state && a.confidence >= 50, "%s at %+.1f %+.1f: %s, confidence %d",
               intent::state_name(c.state), dp, dr, intent::state_name(a.state), (int)a.confidence);
      }
}

}  // namespace

int main() {
  return run_cases("requirements", {
      CASE(requirement_every_key_move_is_made),
      CASE(requirement_every_walk_level_stays_inside_the_body),
      CASE(requirement_the_guard_stops_in_time),
      CASE(requirement_the_self_measurement_is_safe),
      CASE(requirement_the_estimate_names_his_postures),
  });
}
