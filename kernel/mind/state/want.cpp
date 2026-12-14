#include "state/want.h"
#include "util/fmt.h"

namespace kilo {
namespace state {

bool Want::pending() const {
  return rec_.step != KILO_WANT_STEP_NONE && rec_.step < KILO_WANT_STEP_STARTED;
}

void Want::ask(uint8_t kind, uint8_t asker, uint16_t arg, const char* grid, const char* name, uint32_t now_ms) {
  if (pending()) {
    char by[40];
    format(by, sizeof by, "replaced by %s", grid != nullptr ? grid : "?");
    end(KILO_WANT_STEP_REPLACED, KILO_KEY_REASON_NONE, by);
  }
  rec_.step = KILO_WANT_STEP_ASKED;
  rec_.kind = kind;
  rec_.asker = asker;
  rec_.reason = KILO_KEY_REASON_NONE;
  rec_.arg = arg;
  rec_.since_ms = now_ms;
  format(grid_, sizeof grid_, "%s", grid != nullptr ? grid : "");
  format(name_, sizeof name_, "%s", name != nullptr ? name : "");
  record("");
}

void Want::step(uint8_t step) {
  if (!pending() || rec_.step == step) return;
  rec_.step = step;
  record("");
}

void Want::end(uint8_t step, uint8_t reason, const char* detail) {
  if (!pending()) return;
  rec_.step = step;
  rec_.reason = reason;
  record(detail != nullptr ? detail : "");
}

void Want::record(const char* detail) {
  if (events_ != nullptr) events_->want(rec_, grid_, name_, detail);
}

}  // namespace state
}  // namespace kilo
