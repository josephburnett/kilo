// script: the self-measurement routine's poses, tick by tick.
//
// A pose is the four feet as a POSE gives them (in mm): x mm fore-aft from under the
// shoulder (+ forward), z mm below it, whole mm. Every pose is the home
// pose (x 0, z home_z(): the body's STANCE) plus a step's offsets; a step
// moves to its offsets (Move, linearly, in integers), holds (Hold) or
// sweeps the feet's x 1 mm every ticks_per_mm ticks toward its offsets
// (Sweep). A step may also hold the head and the tail (pan, tilt, tail
// in whole degrees; else the posture's, STAND's 0 0 0). The experiments, in order:
//
//   level           stand still 1.5 s: the IMU's offset (with the floor's slope)
//   stairs_pitch    front legs shorter, back longer by 2, 4, 6 mm and the other way, each level held and
//                   reached from below and from above: tilt per mm (the feet's rectangle), hysteresis,
//                   and in the 6 mm jumps the servos' dead time and time constant
//   stairs_roll     the same left and right by 2, 4 mm
//   twist           the body 20 mm forward; LF and RB longer, RF and LB shorter by 1, 2 mm and the other
//                   way: the legs' built-in twist (the point of the pitch's V), their sag
//   splay           nose down; front feet forward and back feet back, then inward, twice: the x scale
//   edge_lf ..      a foot 5 mm up, held (the tripod's lean is data), the feet swept until the centre of
//   edge_rb         mass crosses the diagonal and Kilo tips onto the lifted foot (caught by the floor 5 mm
//                   down): the centre of mass fore-aft and sideways
//   edge_lf_away, edge_lf_toward, edge_rf_away, edge_lb_toward
//                   the same rolled, the mass leaning away from the lifted foot (7 deg) or toward it
//                   (5.3 deg): against the flat sweep of the same foot, the centre of mass's height
//   quick_lf ..     a foot lifted 5 mm in 60 ms and held, then put down; twice at each of two places on the
//   quick_rb        tripod's side of the crossing: how much each leg gives (the tripod's lean against the
//                   mass's distance from its edge) and how the body rings after the kick (its sway)
//   head, tail      on four feet, the legs still: the head turned and the tail swung each way, three
//                   times: which way each goes (the roll follows the mass), and how much mass they move
//   check           six held poses the fit does not use (it is tested on them)
//   level_end       stand still 1 s: the IMU's drift
//
// A sweep ends early on a tip (Measure watches TELEMETRY):
// lifting a foot leans the tripod by itself, so the baseline is the mean of the lifted hold's last
// tip_base_ticks, and a tip is the tilt toward the lifted foot tip_rise_deg above it having risen
// tip_jump_deg within tip_jump_ticks. tip() then makes the sweep go on tip_extra_mm past the x of the tick
// the tip was seen at; tip_up_share of the model's tip from the settle hold's tilt during the lifted
// hold (he tipped as the foot came up) makes the sweep only tip_extra_mm long.
#ifndef KILO_MIND_MEASURE_SCRIPT_H
#define KILO_MIND_MEASURE_SCRIPT_H
#include <stdint.h>
#include "planner/model.h"

namespace kilo {
namespace measure {

using planner::real;

constexpr int kScriptVersion = 3;
// The numbers of the script and of its watch: [loops.measure] (m.measure).
// STANCE's height, whole mm: the poses are laid out about it.
int home_z(const planner::BodyModel& m);

enum class StepKind : uint8_t { Move, Hold, Sweep };

struct Experiment {
  const char* name;
  int8_t lifted;                     // the foot a sweep lifts (planner leg), -1 none
  int16_t tip_pitch_a16, tip_roll_a16;  // the model's tip onto the lifted foot, 1/16 deg
  int8_t foot;                       // a quick lift's foot (no sweep, no tip watch), -1 none
};

constexpr int kExperiments = 21;
extern const Experiment kExperimentTable[kExperiments];

struct Step {
  uint8_t exp;           // kExperimentTable index
  const char* phase;     // the mark's name for this part
  StepKind kind;
  uint16_t ticks;        // Move, Hold: its length; Sweep: its longest
  bool keep_x;           // the x where the step before ended (a sweep's lower and lowered), not dx
  int8_t dx[4];          // the feet's x offsets at the step's end, LF RF RB LB
  int8_t dz[4];          // the legs' z offsets (- = shorter: that corner lower, or that foot lifted)
  bool has_head;         // the head and tail held: head[] at the step's end (a Move from or to the
  int8_t head[3];        // posture's goes from or to 0 0 0); else the posture's
};

constexpr int kMaxSteps = 320;

struct Pose {
  int8_t x[4];
  uint8_t z[4];
  bool has_head;         // pan, tilt, tail held at head[] (whole deg); else the posture's
  int8_t head[3];
};

class Script {
 public:
  explicit Script(const planner::BodyModel& m);  // (which outlives it)
  // Its steps, and its ticks with no sweep ended early.
  int steps() const { return n_; }
  const Step& at(int i) const { return steps_[i]; }
  uint32_t max_ticks() const;
  void reset();
  // The next tick's pose (and whether it begins its step: a mark); false once over.
  bool next(Pose* out, bool* first);
  // A tip seen in the TELEMETRY of script tick tick_seen (above). False if no lifted hold before a
  // sweep or sweep is under way, or this one has tipped already.
  bool tip(uint32_t tick_seen);
  bool done() const { return done_; }
  bool last() const;  // the tick next() gave last is the script's last
  // The step the next tick belongs to (valid until done()), the ticks planned so far.
  int step_index() const { return i_; }
  const Step& step() const { return steps_[i_]; }
  uint32_t tick() const { return t_; }
  // Ticks into its step of the tick next() gave last (0 = the step's first).
  uint32_t into() const { return j_ > 0 ? j_ - 1 : 0; }
  bool tipped() const { return tipped_; }
  uint32_t tipped_at() const { return tipped_at_; }
  // The sweep's x at a script tick it planned (the last kHistory), or the current x.
  int x_at(uint32_t tick) const;

 private:
  uint32_t ticks_of(const Step& s) const;  // of the step under way
  static constexpr int kHistory = 64;
  void begin();
  const planner::BodyModel& m_;
  Step steps_[kMaxSteps];
  int n_ = 0;
  int i_ = 0;
  uint32_t j_ = 0, t_ = 0;
  int x_[4] = {}, z_[4] = {};
  int sx_[4] = {}, sz_[4] = {};
  bool head_on_ = false, shead_on_ = false;
  int head_[3] = {}, shead_[3] = {};
  int sweep_end_ = 0;
  bool tipped_ = false, tip_pending_ = false;
  uint32_t tipped_at_ = 0;
  bool done_ = false;
  struct Hist {
    uint32_t tick;
    int x;
  };
  Hist hist_[kHistory] = {};
};

// The rigid model's rest for feet (xs, zs): all four feet on one plane
// (within measure.touch_mm), else the tripod of the tick before (prev) while possible, else the possible
// tripod with the most margin; *support the feet down.
planner::Attitude rigid_rest(const planner::BodyModel& m, const real xs[4], const real zs[4], uint8_t prev,
                             uint8_t* support);

}  // namespace measure
}  // namespace kilo

#endif
