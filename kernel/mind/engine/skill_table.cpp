// The original Nybble firmware's skills, read from its own file: legacy/InstinctNybble.h, unchanged
// (legacy/README.md). Its arrays are plain int8_t tables in PROGMEM, which means nothing here.
#include "engine/skill.h"
#include "util/str.h"

namespace kilo {
namespace engine {
namespace original {
#define PROGMEM
#include "../../../legacy/InstinctNybble.h"
#undef PROGMEM
}  // namespace original

// The behaviours and the one posture (buttUp) brought back; not here: the gaits, the postures the body
// has (rest, sit, up, calib, zero ...), str (the engine's stretch, engine/stretch.h), wsf (the engine's
// paw wash, engine/paw.h; sitting, the random mode's own), pee (its own engine move), rc (the get-up:
// engine/pop.h) and stand (getting up: the posture moves).
const SkillInfo kSkills[kSkillCount] = {
    {"angry", "ang", "angry", original::ang},
    {"boxing", "bx", "boxing", original::bx},
    {"cheers", "chr", "cheers (a paw raised)", original::chr},
    {"check_around", "ck", "looks around", original::ck},
    {"come_here", "cmh", "come here (beckons)", original::cmh},
    {"dig", "dg", "digs", original::dg},
    {"high_five", "fiv", "high five", original::fiv},
    {"good_boy", "gdb", "good boy", original::gdb},
    {"handstand", "hds", "handstand", original::hds},
    {"hug", "hg", "hug", original::hg},
    {"hi", "hi", "waves hello", original::hi},
    {"handshake", "hsk", "shakes a paw", original::hsk},
    {"hands_up", "hu", "hands up", original::hu},
    {"kick", "kc", "kicks", original::kc},
    {"nod", "nd", "nods", original::nd},
    {"play_dead", "pd", "plays dead", original::pd},
    {"push_up", "pu", "push-ups", original::pu},
    {"scratch", "scrh", "scratches", original::scrh},
    {"sniff", "snf", "sniffs", original::snf},
    {"table", "tbl", "table (stands still, flat)", original::tbl},
    {"wave_head", "wh", "shakes his head", original::wh},
    {"butt_up", "buttUp", "bows, rear up", original::buttUp},
};

int find_skill(const char* name) {
  if (name == nullptr) return -1;
  for (int i = 0; i < kSkillCount; i++)
    if (str_eq(kSkills[i].name, name) || str_eq(kSkills[i].token, name)) return i;
  return -1;
}

}  // namespace engine
}  // namespace kilo
