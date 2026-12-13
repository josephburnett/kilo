// events: what the parts of the mind that are not the recorder's own tell the flight recorder, as
// typed records (protocol/spec.toml "The typed records": enum walk_record PLAY_BEGIN.., structs
// rec_*). The remote and the behaviour runner hold a pointer to it (null: nothing recorded); the
// recorder (record/recorder.h) writes each call as one record with the mind's clock.
#ifndef KILO_MIND_RECORD_EVENTS_H
#define KILO_MIND_RECORD_EVENTS_H
#include <stdint.h>

namespace kilo {
namespace record {

class EventLog {
 public:
  // A remote key's outcome (rec_key): arg EVENT IR_KEY's, grid and label the key's ("?" and "" for a key of
  // no action table entry), outcome enum key_outcome, reason enum key_reason, detail the log line's words.
  virtual void key_outcome(uint16_t arg, const char* grid, const char* label, uint8_t outcome, uint8_t reason,
                           const char* detail) = 0;
  // The behaviour chose another activity (rec_choice): its name, why, the drives in percent.
  virtual void choice(const char* chosen, const char* reason, uint8_t energy, uint8_t curiosity, uint8_t sociability,
                      uint8_t arousal) = 0;

 protected:
  ~EventLog() = default;
};

}  // namespace record
}  // namespace kilo

#endif
