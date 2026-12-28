// events: what the parts of the mind that are not the recorder's own tell the flight recorder, as
// typed records (protocol/wire.toml "The typed records": enum walk_record PLAY_BEGIN.., structs
// rec_*). The remote, the wish (state/want.h), the behaviour
// runner, the alive layer and the request path (request/request.h) hold a pointer to it (null: nothing recorded); the
// recorder (record/recorder.h) writes each call as one record with the mind's clock.
#ifndef KILO_MIND_RECORD_EVENTS_H
#define KILO_MIND_RECORD_EVENTS_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace record {

class EventLog {
 public:
  // A remote key's outcome (rec_key): arg EVENT IR_KEY's, grid and label the key's ("?" and "" for a key of
  // no action table entry), outcome enum key_outcome, reason enum key_reason, detail the log line's words.
  virtual void key_outcome(uint16_t arg, const char* grid, const char* label, uint8_t outcome, uint8_t reason,
                           const char* detail) = 0;
  // A move asked of the request path and its answer, or the end of one that had the body (what RELEASE: reason
  // why, NONE when it ended by itself) (rec_request): asker enum request_asker, what enum
  // request_what, reason enum key_reason (refused), check enum request_check, posture enum posture (255:
  // none), id the play or the maker's ticket; name what was asked, detail why it was refused.
  virtual void request(uint8_t asker, uint8_t what, bool accepted, uint8_t reason, uint8_t check, uint8_t posture,
                       uint32_t id, const char* name, const char* detail) = 0;
  // What the arbiter is told (rec_turn; kernel/mind/state/owner.h), before it hears it; name: what is asked for or began.
  virtual void turn(const kilo_rec_turn_t& t, const char* name) = 0;
  // Who has the body changed (state/owner.h, now_activity): granted, released or taken; name the move under way.
  virtual void activity(const kilo_now_activity_t& a, const char* name) = 0;
  // The wish changed (state/want.h, now_want): grid the key's ("laptop"), name what was asked, detail why it
  // ended (refused, replaced by ...).
  virtual void want(const kilo_now_want_t& w, const char* grid, const char* name, const char* detail) = 0;
  // A named move refused for the battery (the request path's gate): a REFUSED trick run, with why.
  virtual void move_refused(const char* move, const char* why) = 0;
  // ... and the numbers of it, just before (rec_pack_refusal).
  virtual void pack_refused(const kilo_rec_pack_refusal_t& /*r*/, const char* /*move*/) {}
  // The behaviour chose another activity (rec_choice): its name, why, the drives in percent.
  virtual void choice(const char* chosen, const char* reason, uint8_t energy, uint8_t curiosity, uint8_t sociability,
                      uint8_t arousal) = 0;
  // The random mode drew a trick or let one go (rec_trick_choice): event enum trick_choice, asked: for a key.
  virtual void trick_choice(uint8_t event, bool asked, const char* trick, const char* why) = 0;

  // A move asked of its maker, and what was made of it (engine/make.h): name the move's.
  virtual void make(const kilo_rec_make_t& /*asked*/, const char* /*name*/) {}
  virtual void made(const kilo_rec_made_t& /*m*/, const char* /*name*/, const char* /*why*/, const char* /*where*/) {}

  // What the model said of a posture the board changes to by itself, and what the check found of it (the plays' the
  // recorder reads off the player; engine/move_records.h). name: the posture.
  virtual void foreseen(const char* /*name*/, const kilo_rec_foresee_t& /*asked*/, const kilo_rec_foreseen_t& /*says*/,
                        const kilo_rec_check_t& /*check*/) {}

  // What the mind asked of the board at its start and did not get (link/body_reading.h).
  virtual void board_ask(const kilo_rec_board_ask_t& /*a*/) {}

 protected:
  ~EventLog() = default;
};

}  // namespace record
}  // namespace kilo

#endif
