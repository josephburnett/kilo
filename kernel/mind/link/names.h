// names: printable names for message types and the spec's enums, for log
// lines, from the generated proto/kilo_names.h
// (kernel/host/tests/test_names.cpp checks them against
// protocol/gen/kilo_protocol.py).
//
// Every function returns a static string; unknown values give "?".
#ifndef KILO_MIND_LINK_NAMES_H
#define KILO_MIND_LINK_NAMES_H
#include <stdint.h>

namespace kilo {

const char* msg_name(uint8_t type);
const char* event_name(uint8_t code);
const char* ack_status_name(uint8_t status);
const char* mode_name(uint8_t mode);
const char* reset_cause_name(uint8_t cause);
const char* config_state_name(uint8_t state);
// A kilo_frame_status, in the words the laptop's codec uses (kilo/link/codec.py:
// "bad_cobs", "bad_crc", "bad_length", "unknown_type", "overflow"), and
// "bad_payload_len", which that codec calls "bad_length" too.
const char* frame_status_name(uint8_t status);

}  // namespace kilo

#endif
