// The floor's echo learned from a recording (learn/floor.h), on made runs: the slow nod (measure/head_sweep.h) on a made
// floor with nothing near, heard by a sensor whose rule is not the model's (another part of its cone answers, the echo
// reads later, and a share of the echoes some waves later still), recorded by a mind that has the plain model. What the
// learner says of that recording is held against what the run was made with.
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>
#include "learn/floor.h"
#include "made_recording.h"
#include "measure/head_sweep.h"
#include "power/battery.h"
#include "tests/check.h"

using namespace kilo;

namespace {

void test_the_nod() {
  const ModelNumbers n;
  measure::SweepLook looks[measure::kNodLooks];
  measure::head_nod(n, looks);
  int downs = 0, sides = 0;
  double pan = 0, tilt = 0;
  for (const measure::SweepLook& l : looks) {
    CHECKF(l.tilt == 0 || l.tilt == KILO_JOINT_HEAD_TILT_LO, "level or as far down as the head goes: %.0f", l.tilt);
    const double far = std::max(std::fabs(l.pan - pan), std::fabs(l.tilt - tilt));
    CHECKF(l.for_s >= far / l.dps + n.loops.measure.sweep_hold_s - 1e-9, "the head is there, and still, before the next: %.2f s for %.0f deg", l.for_s, far);
    if (l.tilt != tilt) {
      CHECKF(l.pan == pan && l.dps == n.loops.measure.nod_dps, "a nod is the tilt alone, at the nod's rate: %.0f deg/s", l.dps);
      downs += l.tilt < tilt;
    } else {
      sides += l.pan != pan;
    }
    pan = l.pan, tilt = l.tilt;
  }
  CHECKF(downs == 3 * measure::kNods && sides == 3, "%d nods, the head put %d times to another side", downs, sides);
  CHECKF(pan == 0 && tilt == 0, "it ends where it began");
  measure::SweepLook either[measure::kLooksMost];
  CHECK(measure::head_looks(n, measure::Looks::Nod, either) == measure::kNodLooks && measure::head_looks(n, measure::Looks::Sweep, either) == measure::kSweepLooks);
}

// The nod heard by a sensor with a rule, recorded by a mind that has the plain one; what the learner makes of it.
void recovers(const char* what, double answer, double late, double late_share, double late_most) {
  ModelNumbers plain, heard = plain;
  heard.model.sensor.floor_answer_deg = answer, heard.model.sensor.floor_late_mm = late;
  const state::Body truth(power::spec_moves(), heard), model(power::spec_moves(), plain);
  made::Off off;
  off.range_noise_mm = 0.5, off.floor_late_share = late_share, off.floor_late_most_mm = late_most;
  made::Made m;
  CHECK(made::named("nod", 3, truth, &m, &off, nullptr));
  made::How how;
  how.blind = true;  // (the floor's echo is read from the board's streams alone)
  const std::vector<uint8_t> blocks = made::recording_of(m, "made nod", model, how);
  recording::Recording r;
  CHECK(r.open(blocks.data(), blocks.size()));
  const learn::Gathered g(r, model);
  const learn::FloorSeen seen = learn::floor_seen(g);
  const learn::FloorFit f = learn::floor_fit(model, seen);
  std::printf("%s: %zu readings of %d in %d looks, the beam %.0f to %.0f deg down; the part of the cone %.2f +-%.2f (made with %.1f), late %.1f +-%.1f mm (%.1f); "
              "within -%.1f and +%.1f; left %.2f mm a reading, the plain rule %.2f; tied %.2f\n",
              what, seen.heard.size(), seen.looked, seen.looks, seen.down_lo, seen.down_hi, f.is.answer, f.sd.answer, answer, f.is.late, f.sd.late, late, f.under, f.over, f.left_mm,
              f.left_model_mm, f.tied);
  CHECKF(f.any && f.told_answer && seen.looks >= 3, "%zu readings", seen.heard.size());
  if (!f.any) return;
  // the nod goes through every angle his neck reaches: both numbers are told, to the step the part is looked for by
  CHECKF(std::fabs(f.is.answer - answer) <= 1.0 && std::fabs(f.is.late - late) <= 2.0, "%s: %.2f deg and %.1f mm, made with %.1f and %.1f", what, f.is.answer, f.is.late, answer, late);
  CHECKF(f.under >= 0 && f.under < 3 && f.over >= (late_share > 2 * 0.025 ? made::kWaveMm : 0) && f.over <= late_most + 3, "the window -%.1f +%.1f", f.under, f.over);
  CHECKF(f.left_mm < 3 && (std::fabs(answer - plain.model.sensor.floor_answer_deg) + std::fabs(late - plain.model.sensor.floor_late_mm) < 1 || f.left_mm < f.left_model_mm),
         "what is left: %.2f mm, the plain rule %.2f", f.left_mm, f.left_model_mm);
  CHECKF(std::fabs(learn::floor_leaves(model, seen, f.is) - f.left_mm) < 1e-9, "what a rule leaves is asked the same way");
}

// A floor that answers the steep looks alone, and a thing in the room that the flattest ones hear from as far off as a
// floor could be: the thing is not the floor's echo, and does not widen the window.
void test_a_thing_beyond_the_silence() {
  const ModelNumbers n;
  const state::Body model(power::spec_moves(), n);
  const double silent_from = 48, silent_to = 20;
  made::Made m;
  CHECK(made::named("nod", 3, model, &m, nullptr, nullptr));
  made::How how;
  how.blind = true;
  const std::vector<uint8_t> blocks = made::recording_of(m, "made nod", model, how);
  recording::Recording r;
  CHECK(r.open(blocks.data(), blocks.size()));
  learn::Gathered g(r, model);
  const learn::FloorFit all = learn::floor_fit(model, learn::floor_seen(g));
  int silent = 0, thing = 0;
  for (learn::Sounded& s : g.sounded) {
    const state::Beam beam = state::beam_of(model, s.pitch, s.roll, {s.pan, s.tilt});
    if (beam.down <= n.model.sensor.ultrasonic_floor_tilt_deg || beam.down >= silent_from) continue;
    if (beam.down > silent_to) s.mm = 0, silent++;
    else s.mm = 1.8 * (beam.rise + s.height) / sin(learn::radians(beam.down)), thing++;
  }
  const learn::FloorSeen seen = learn::floor_seen(g);
  const learn::FloorFit f = learn::floor_fit(model, seen);
  double flattest = 90;
  for (const learn::FloorHeard& h : seen.heard) flattest = std::min(flattest, h.down);
  std::printf("a thing beyond the silence: %d readings of it, %d silent; %zu of the floor, the flattest %.0f deg down; within -%.1f and +%.1f, with the floor alone -%.1f +%.1f\n", thing, silent,
              seen.heard.size(), flattest, f.under, f.over, all.under, all.over);
  CHECKF(thing > 0 && silent >= n.loops.floor.readings_min, "%d readings of the thing, %d silent", thing, silent);
  CHECKF(f.any && flattest >= silent_from, "the flattest that counts: %.0f deg", flattest);
  CHECKF(f.over <= all.over + 1, "the window +%.1f mm, with the floor alone +%.1f", f.over, all.over);
}

// A walk with the head level says nothing of the floor.
void test_too_little() {
  const ModelNumbers n;
  const state::Body model(power::spec_moves(), n);
  made::Made m;
  const made::Which which{"walk", 3, false};
  CHECK(which.make(model, &m));
  made::How how;
  how.blind = true;
  const std::vector<uint8_t> blocks = made::recording_of(m, which.mark(), model, how);
  recording::Recording r;
  CHECK(r.open(blocks.data(), blocks.size()));
  const learn::Gathered g(r, model);
  const learn::FloorSeen seen = learn::floor_seen(g);
  const learn::FloorFit f = learn::floor_fit(model, seen);
  CHECKF(!f.any && seen.heard.empty(), "a walk with the head level says no floor's echo: %zu readings", seen.heard.size());
}

}  // namespace

int main() {
  test_the_nod();
  recovers("the near rim, no later", 15, 0, 0, 0);
  recovers("past the axis and late", -7, 18, 0, 0);
  recovers("the axis, late, a quarter of the echoes waves later", 0, 26, 0.25, 21);
  test_a_thing_beyond_the_silence();
  test_too_little();
  return report("test_floor");
}
