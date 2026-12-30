// head_sweep: the head's slow moves that he is measured by, his legs still. The sweep, the run his neck is learned from
// (learn/neck.h): pans end to end at three tilts and nods at three pans, slowly enough that his pictures do not smear and
// the points he follows stay followed all the way, with a still moment at every end. And the nod, the run the floor's
// echo is learned from (learn/floor.h): standing, the head from level to as far down as it goes and back, kNods times,
// straight ahead and to each side, slowly enough that the distance sensor reads the floor at every angle on the way.
// What the looks are is said here and nowhere else: the mind makes them on Kilo (HeadSweep, by the head's requests: his
// legs are nobody's for it) and the made runs make the same (kernel/host/made_scene.h "sweep", "nod"). The numbers are
// [loops.measure] sweep_* and nod_*.
#ifndef KILO_MIND_MEASURE_HEAD_SWEEP_H
#define KILO_MIND_MEASURE_HEAD_SWEEP_H
#include <stdint.h>
#include "proto/kilo_model.h"

namespace kilo {
namespace measure {

struct SweepLook {
  double pan, tilt;  // deg, + left and nose up: where the head is told
  double dps;        // ... how fast
  double for_s;      // ... and for how long before the next: the way there and the still moment
};
constexpr int kSweepLooks = 12;
// The looks, in order, from the head at (0, 0) and back to it.
void head_sweep(const ModelNumbers& n, SweepLook out[kSweepLooks]);
double head_sweep_s(const ModelNumbers& n);  // all of it
constexpr int kNods = 3, kNodLooks = 3 * (1 + 2 * kNods) + 1;
void head_nod(const ModelNumbers& n, SweepLook out[kNodLooks]);
enum class Looks : uint8_t { Sweep, Nod };
constexpr int kLooksMost = kNodLooks > kSweepLooks ? kNodLooks : kSweepLooks;
// Those of either, and how many.
int head_looks(const ModelNumbers& n, Looks which, SweepLook out[kLooksMost]);

// Who makes the looks: the Mind, through the request path.
class SweepHost {
 public:
  virtual bool sweep_look(const SweepLook& look) = 0;  // false: refused
  virtual bool sweep_sight(bool on) = 0;               // sight put to use for it, or no longer
 protected:
  ~SweepHost() = default;
};

// The sweep on Kilo: each look asked at its time. It takes nobody's turn: his legs stay whose they are, and whatever moves
// him meanwhile ends it (the Mind says so: stop()).
class HeadSweep {
 public:
  HeadSweep(const ModelNumbers& n, SweepHost& host) : n_(n), host_(host) {}
  const char* begin(uint64_t now_us, Looks which = Looks::Sweep);  // null: begun; else why not
  void poll(uint64_t now_us);
  void stop();                         // the head back to straight ahead, sight no longer in use for it
  bool on() const { return at_ >= 0; }

 private:
  const ModelNumbers& n_;
  SweepHost& host_;
  Looks which_ = Looks::Sweep;
  int at_ = -1;            // the look last asked; -1: no sweep
  uint64_t next_us_ = 0;   // when the one after it is asked
};

}  // namespace measure
}  // namespace kilo

#endif
