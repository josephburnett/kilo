// stages: the learning stages ([learning] in protocol/streams.toml; streams::kLearning, their table) as what runs them needs
// them: what each one's rows were made from, and so which are to be made again, and why.
//
// A stage says all it reads: the streams (`of`: a boot's recording, or the rows of stages before it), the model's numbers
// (`goes_by`) and the code that works it out (`code`: with all that code is made with, which the caller finds). Its rows hold as long as none of these is another. Nothing else makes a stage run, so
// one that reads what it does not say goes stale unseen: tools/tests/test_logs_learning.py holds the table to the code.
//
// The caller (tools/kilo/logs/learning.py) opens the recordings, runs the due ones in the table's order and keeps the rows.
#ifndef KILO_MIND_LEARN_STAGES_H
#define KILO_MIND_LEARN_STAGES_H
#include <stdint.h>
#include <map>
#include <string>
#include "proto/kilo_streams.h"

namespace kilo {
namespace learn {

const streams::Learning* find_stage(const std::string& name);  // null: none
// Whether a list of a row's (separated by spaces) names it: whole, by its table, with * for a part of a name; one after a !
// takes away what is named before it.
bool names(const char* list, const std::string& name);

enum class Input : uint8_t { Recording, Rows, Number, Code };

class Learner {
 public:
  // What there is now: a boot's recording ("44"), a stream's rows of a boot ("PLAY_SHOWS 44"; as kept, and again when they are
  // made), a number ("loops.watch.near_deg"), a file of a stage's code ("play_shows kernel/mind/watch/watch.h").
  void now(Input what, const std::string& name, const std::string& value);
  // Whether the stage is to be run (over that boot; 0: over all), and why.
  bool due(const streams::Learning& stage, uint32_t boot, std::string* why) const;
  // It was, on what there is now.
  void made(const streams::Learning& stage, uint32_t boot);
  // What the stages' rows were made from, to go on from the next time. False: not such a text (nothing is known then).
  std::string text() const;
  bool read(const std::string& text);

 private:
  using From = std::map<std::string, uint64_t>;  // an input: its digest
  From from(const streams::Learning& stage, uint32_t boot) const;
  std::map<std::string, uint64_t> recordings_, rows_, numbers_, code_;
  std::map<std::string, From> made_;  // by stage and boot
};

}  // namespace learn
}  // namespace kilo

#endif
