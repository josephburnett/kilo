// numbers: the model's numbers the learning goes by: the spec's, or others it was given for a run ("what would another choice of
// them have learned": learn.h kl_go_by, `kilo.logs refresh --set`). One set for a process, as a stage's rows are all made with one.
// In double: what is learned is rounded for people, not for the Pi.
#ifndef KILO_MIND_LEARN_NUMBERS_H
#define KILO_MIND_LEARN_NUMBERS_H
#include "proto/kilo_model.h"

namespace kilo {
namespace learn {

using LearnNumbers = Numbers<double>;
const LearnNumbers& numbers();
void go_by(const LearnNumbers& n);

}  // namespace learn
}  // namespace kilo

#endif
