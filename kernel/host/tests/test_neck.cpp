// The neck learned from a recording (learn/neck.h), on made runs: the head's slow sweep (measure/head_sweep.h) in a made room,
// drawn with a neck that is not the model's (tipped, leaned, its servos turning less than they are told, the lens another),
// through the real workers of sight into a recording. What the learner says of that recording, told the plain model, is
// held against what the run was drawn with.
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>
#include "learn/neck.h"
#include "made_recording.h"
#include "measure/head_sweep.h"
#include "power/battery.h"
#include "tests/check.h"

using namespace kilo;

namespace {

// A sweep short enough for a test: as wide as it must be for the fit, as fast as a made camera of his kind follows.
ModelNumbers numbers() {
  ModelNumbers n;
  n.loops.measure.sweep_pan_deg = 40, n.loops.measure.sweep_tilt_deg = 15, n.loops.measure.sweep_dps = 30, n.loops.measure.sweep_hold_s = 0.3;
  return n;
}

void test_the_sweep() {
  const ModelNumbers n;  // the model's own
  measure::SweepLook looks[measure::kSweepLooks];
  measure::head_sweep(n, looks);
  int pans = 0, nods = 0;
  double pan = 0, tilt = 0, s = 0;
  for (const measure::SweepLook& l : looks) {
    CHECKF(std::fabs(l.pan) <= n.loops.measure.sweep_pan_deg && std::fabs(l.tilt) <= n.loops.measure.sweep_tilt_deg, "%.0f %.0f", l.pan, l.tilt);
    CHECKF(l.dps == n.loops.measure.sweep_dps, "every look as slow as the sweep: %.0f", l.dps);
    const double far = std::max(std::fabs(l.pan - pan), std::fabs(l.tilt - tilt));
    CHECKF(l.for_s >= far / l.dps + n.loops.measure.sweep_hold_s - 1e-9, "the head is there, and still, before the next: %.2f s for %.0f deg", l.for_s, far);
    pans += std::fabs(l.pan - pan) >= 2 * n.loops.measure.sweep_pan_deg && l.tilt == tilt;
    nods += std::fabs(l.tilt - tilt) >= 2 * n.loops.measure.sweep_tilt_deg && l.pan == pan;
    pan = l.pan, tilt = l.tilt, s += l.for_s;
  }
  CHECKF(pans == 3 && nods == 3, "%d pans end to end and %d nods", pans, nods);
  CHECKF(pan == 0 && tilt == 0, "it ends where it began");
  CHECKF(std::fabs(s - measure::head_sweep_s(n)) < 1e-9 && s < 90, "%.0f s in all", s);
  // slow enough that a picture does not smear: the turn over his longest exposure, in pixels of the working picture
  const state::Body b(power::spec_moves(), n);
  const double smear = n.loops.measure.sweep_dps * 0.016 * state::px_per_deg(b, 320);
  CHECKF(smear < n.model.points.blur_px, "%.2f px of smear at %d deg/s", smear, (int)n.loops.measure.sweep_dps);
}

struct Drawn {
  double tip, lean, pan, tilt, lens;
};

// The sweep drawn with a neck, recorded by a mind that has the plain one; what the learner makes of it.
void recovers(const char* what, const Drawn& d, bool his) {
  ModelNumbers plain = numbers(), drawn = plain;
  drawn.model.head.pan_tip_deg = d.tip, drawn.model.head.pan_lean_deg = d.lean, drawn.model.head.pan_scale = d.pan, drawn.model.head.tilt_scale = d.tilt;
  drawn.model.camera.focal *= d.lens;
  const state::Body truth(power::spec_moves(), drawn), model(power::spec_moves(), plain);
  made::Made m;
  const made::Which which{"sweep", 3, his};
  CHECK(which.make(truth, &m));
  const std::vector<uint8_t> blocks = made::recording_of(m, which.mark(), model);
  recording::Recording r;
  CHECK(r.open(blocks.data(), blocks.size()));
  // the picture is later than its stamp says by what the made camera takes: the fit finds it as the head's lateness
  const double late = m.scene->lag_ms();
  for (const bool motions : {false, true}) {
    const learn::NeckSeen seen = learn::neck_seen(r, model, motions, true);
    const learn::NeckFit f = learn::neck_fit(model, seen);
    std::printf("%s%s, by %s: %zu pairs in %d stretches, things %.0f mm off; tip %.2f +-%.2f (drawn %.1f), lean %.2f +-%.2f (%.1f), pan %.3f +-%.3f (%.2f), "
                "tilt %.3f +-%.3f (%.2f), lens %.3f +-%.3f (%.2f), late %.1f +-%.1f ms (%.1f); left %.3f deg of %.3f, the plain neck %.3f; %d rounds\n",
                what, his ? " (his camera)" : "", seen.by_points ? "points" : "the picture's motion", seen.pairs.size(), seen.stretches, seen.far_mm, f.is.tip, f.sd.tip,
                d.tip, f.is.lean, f.sd.lean, d.lean, f.is.pan, f.sd.pan, d.pan, f.is.tilt, f.sd.tilt, d.tilt, f.is.lens, f.sd.lens, d.lens, f.is.late_ms, f.sd.late_ms, late,
                f.left_deg, f.moved_deg, f.left_plain_deg, f.rounds);
    CHECKF(seen.by_points == !motions && seen.steady && f.any, "%zu pairs", seen.pairs.size());
    if (!f.any) continue;
    const bool tipped = d.tip > 10;
    // each number within three of its own spreads of what was drawn, and no further off than is worth having. An upright
    // neck rolls no picture, so the lens and the shares come as products: held below. The picture's own motion is of
    // 80 x 60 and has the whole picture move as its middle does: it is held more loosely
    const double k = motions ? 2.5 : 1;
    const double is[] = {f.is.tip, f.is.lean, f.is.pan, f.is.tilt, f.is.lens}, sd[] = {f.sd.tip, f.sd.lean, f.sd.pan, f.sd.tilt, f.sd.lens};
    const double was[] = {d.tip, d.lean, d.pan, d.tilt, d.lens}, room[] = {(tipped ? 1.0 : 2.0) * k, 1.0 * k, 0.03 * k, 0.03 * k, 0.03 * k};
    const char* const name[] = {"tip", "lean", "pan", "tilt", "lens"};
    for (int i = 0; i < 5; i++) {
      if ((!tipped && i >= 2) || (motions && i == 4)) continue;  // (the picture's own motion reads a turn long: its lens is not held to)
      CHECKF(f.told[i] && std::isfinite(sd[i]), "%s by %s: %s told", what, motions ? "motion" : "points", name[i]);
      CHECKF(std::fabs(is[i] - was[i]) <= std::min(3 * sd[i], room[i]), "%s by %s: %s %.3f +-%.3f, drawn %.3f", what, motions ? "motion" : "points", name[i], is[i],
             sd[i], was[i]);
    }
    CHECKF(!f.told[5] && f.is.late_ms == 0, "steady turns do not say how late the head is");
    // what a servo's turn shows as, by the model's lens: good to what near things add
    const double near = motions ? 0.1 : std::max(0.03, f.off_axis);
    CHECKF(std::fabs(f.is.pan * f.is.lens - d.pan * d.lens) < near && std::fabs(f.is.tilt * f.is.lens - d.tilt * d.lens) < near,
           "what a servo's turn shows as: pan %.3f, tilt %.3f; drawn %.3f, %.3f", f.is.pan * f.is.lens, f.is.tilt * f.is.lens, d.pan * d.lens, d.tilt * d.lens);
    CHECKF(f.off_axis > 0.005 && f.off_axis < 0.15, "the lens off the axes may add %.3f", f.off_axis);
    CHECKF(f.left_deg < (tipped ? f.left_plain_deg / 5 : f.left_plain_deg + 0.01), "what is left: %.3f deg, the plain neck %.3f", f.left_deg, f.left_plain_deg);
    // the same pairs with the lens held at the model's: each share is then what shows of it by that lens
    const learn::NeckFit h = learn::neck_fit(model, seen, true);
    CHECKF(h.any && !h.told[4] && h.is.lens == 1 && std::fabs(h.is.tip - d.tip) <= 3 * k, "the lens held: tip %.2f", h.is.tip);
    CHECKF(std::fabs(h.is.tilt - d.tilt * d.lens) <= 0.03 * k, "the lens held: the tilt's share %.3f, drawn %.3f by a lens of %.2f", h.is.tilt, d.tilt, d.lens);
  }
  // every pair, the steady and the others: the made servos follow after a wait and nothing else, so it says the same, and
  // how much later than its stamp the made camera has the picture (which the model, told nothing, takes for the head's)
  const learn::NeckFit all = learn::neck_fit(model, learn::neck_seen(r, model, false, false));
  CHECKF(all.any && std::fabs(all.is.tip - d.tip) < 1.5 && all.told[5] && std::fabs(all.is.late_ms - late) < 4, "every pair: tip %.2f, late %.1f ms (%.1f)", all.is.tip,
         all.is.late_ms, late);
}

void test_too_little() {
  const ModelNumbers n;
  const state::Body model(power::spec_moves(), n);
  made::Made m;
  const made::Which which{"walk", 3, false};
  CHECK(which.make(model, &m));
  const std::vector<uint8_t> blocks = made::recording_of(m, which.mark(), model);
  recording::Recording r;
  CHECK(r.open(blocks.data(), blocks.size()));
  const learn::NeckSeen seen = learn::neck_seen(r, model);
  const learn::NeckFit f = learn::neck_fit(model, seen);
  CHECKF(!f.any && seen.pairs.empty(), "a walk with the head still says no neck: %zu pairs", seen.pairs.size());
}

}  // namespace

int main() {
  test_the_sweep();
  recovers("a tipped neck", {47, 3, 0.9, 0.82, 0.94}, false);
  recovers("a tipped neck", {47, 3, 0.9, 0.82, 0.94}, true);
  recovers("the plain neck", {0, 0, 1, 1, 1}, false);
  test_too_little();
  return report("test_neck");
}
