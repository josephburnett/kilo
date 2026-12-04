// keys: the Petoi IR remote's key table and the key map. The body decodes the remote (NEC,
// address 0x00) and relays each key as EVENT IR_KEY, arg = the command byte
// | 0x100 for a held-key repeat.
//
// Keys are named by grid, as the owner reads the remote: columns A B C left
// to right, rows 1-7 bottom to top (B7 is the top middle). The owner's map
// of 2026-11-15 (remote.h says what each key does):
//
//   A7 0xA2 sleep (rest)      B7 0x62 faster            C7 0xE2 freeze
//   A6 0x22 turn left / steer B6 0x02 stand and stop    C6 0xC2 turn right / steer
//   A5 0xE0 behaviour         B5 0xA8 slower            C5 0x90 calibration posture
//   A4 0x68 trot              B4 0x98 crawl             C4 0xB0 walk
//   A3 0x30 hi (wave)         B3 0x18 table             C3 0x7A handshake
//   A2 0x10 scratch           B2 0x38 kick              C2 0x5A come here
//           rows 3 and 2 (Kind::Trick, 2026-12-02): the original firmware's
//           tricks, made from the model (engine/skill.h, docs/tricks.md);
//           again: back to the posture it started from. The owner asked for
//           push-ups on B3 and boxing on C2; the model has push-ups roll him
//           onto his side and boxing fall back, so they play only from the
//           laptop and the two safest others took their keys.
//   A1 0x42 rear up (the engine's, engine/rear.h; again or any key: down
//           the way he went up), only with the rear-up key on (below); A2
//           until 2026-11-22, B2 until 2026-11-17
//   B1 0x4A the get-up (Kind::Righting, docs/righting.md): lying on a side
//           or his back, he rights himself by moves planned on the body
//           model; refused (a log line) when he is not lying there. Since
//           2026-12-04 he does it by himself once he has lain still for 2 s
//           (Mind::righting_step); B1 asks for it by hand (again after the
//           tries gave up, or a key stopped it); 2026-11-22
//   C1 0x52: nothing (logged as ignored)
//
// C5 pressed twice with no key between: the calibration posture, then the
// self-measurement (remote.h; docs/self-measurement.md).
//
// Row 1 holds the owner's experiments, one a key, the owner calling A1 "A"
// and B1 "B": A1 the rear-up, B1 the get-up by hand, C1 free.
//
// The rear-up key is OFF unless switched on (docs/rear-up-trick.md, the
// switch): off, A1 does nothing, like C1. The
// switch is KILO_REAR_UP: make -C kernel KILO_REAR_UP=1
// (MindConfig::rear_up_key, which the Mind passes to set_rear_up_key());
// kilo-mind-host --rear-up.
//
// Each key's legacy meaning (the original firmware's remote table) is kept
// for reference. There is no shutdown key.
#ifndef KILO_MIND_REMOTE_KEYS_H
#define KILO_MIND_REMOTE_KEYS_H
#include <stdint.h>

namespace kilo {
namespace remote {

constexpr uint16_t kRepeat = 0x100;

enum class Kind : uint8_t { Ignore, Posture, Gait, Speed, Turn, Freeze, Behaviour, Trick, Righting };

struct Key {
  uint8_t command;     // NEC command byte
  const char* grid;    // "B7"
  const char* legacy;  // what the legacy firmware did with it
  Kind kind;           // what the mind does
  const char* name;    // the posture, the gait pattern, the turn ("left"), "faster" / "slower", or the trick
  const char* label;   // what the key does, for the log ("stand", "faster", "none")
};

constexpr int kKeys = 21;
extern const Key kKeyTable[kKeys];  // row by row from the top, as on the remote

const Key* key_for(uint8_t command);
// The command byte and whether it is a held-key repeat.
inline uint8_t key_command(uint16_t arg) { return (uint8_t)(arg & 0xFF); }
inline bool key_repeat(uint16_t arg) { return (arg & kRepeat) != 0; }
// The key's entry (C1 too, Kind::Ignore), or null
// for a held-key repeat or a key of another remote. With the rear-up key
// off, A1's entry is a Kind::Ignore one ("none").
const Key* action_for(uint16_t arg);
// A trick one of the keys plays (rows 2-3, A1): the random mode leaves those to the keys.
bool on_a_key(const char* trick);
// 1: A1 plays the rear-up; 0 (the default, and anything else): A1 does nothing.
void set_rear_up_key(uint8_t on);
uint8_t rear_up_key();
// "B6 (0x02, stand)", "B6 (0x02, stand) repeat", "? (0x45)": a key for the log.
void describe(uint16_t arg, char* buf, uint32_t cap);

}  // namespace remote
}  // namespace kilo

#endif
