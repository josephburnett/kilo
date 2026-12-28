#include "learn/numbers.h"

namespace kilo {
namespace learn {

namespace {
LearnNumbers in_force;
}
const LearnNumbers& numbers() { return in_force; }
void go_by(const LearnNumbers& n) { in_force = n; }

}  // namespace learn
}  // namespace kilo
