// The cost of one pair of pictures (vision/self_motion.h) on this machine (`make bench`), optimised as the
// kernel is. X25519, which the Pi times at boot (src/plannerbench.h "noise bench"), is timed beside it: the
// Pi's time for that over this machine's is a rough factor from here to the Pi. The least of many runs, so
// other work on this machine does not count.
#include <chrono>
#include <cstdio>

#include "third_party/monocypher/monocypher.h"
#include "made_pictures.h"
#include "vision/self_motion.h"

using namespace kilo::vision;

namespace {

template <class F>
double least_us(int runs, F f) {
  double least = 1e12;
  for (int i = 0; i < runs; ++i) {
    const auto t = std::chrono::steady_clock::now();
    f();
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t).count();
    if (us < least) least = us;
  }
  return least;
}

SelfMotionWork work;
SelfMotionResult result;

}  // namespace

int main() {
  uint8_t secret[32] = {9, 1}, open[32];
  const double x25519 = least_us(300, [&] { crypto_x25519_public_key(open, secret); });
  std::printf("self motion bench (host): X25519 keygen %.1f us; budget on the Pi %d us a pair\n", x25519,
              KILO_MODEL_CAMERA_MOTION_BUDGET_US);
  for (int width : {80, 160}) {
    const uint8_t mask[made::kW * made::kH] = {1};  // one pixel: every check of the mask is made
    for (int moving = 0; moving < 2; ++moving) {
      made::Look a, b;
      a.noise = b.noise = 1;
      b.grain = 1;
      b.at = {6, -3, 2};
      if (moving) b.seed = 99;  // another scene: every block is looked for twice
      const made::Pixels p = made::picture(a, width), q = made::picture(b, width);
      const int h = width * 3 / 4;
      const double us = least_us(300, [&] {
        self_motion({p.data(), width, h, width}, {q.data(), width, h, width}, mask, width, work, result);
      });
      std::printf("  %3d x %3d, %-22s %7.1f us (%.2f x X25519), quality %d\n", width, h,
                  moving ? "nothing alike:" : "the same scene, moved:", us, us / x25519, result.motion.quality);
    }
  }
  return 0;
}
