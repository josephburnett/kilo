// stats: the link's counters. (No count of undecodable payloads: the codec
// checks every known type's length, so a frame that decodes always unpacks.)
#ifndef KILO_MIND_LINK_STATS_H
#define KILO_MIND_LINK_STATS_H
#include <stdint.h>
#include "proto/kilo_frame.h"
#include "proto/kilo_protocol.h"

namespace kilo {

struct LinkStats {
  uint32_t frames_rx;
  uint32_t frames_tx;
  uint32_t bytes_rx;
  uint32_t bytes_tx;
  // Per kilo_frame_status (index 1..6: bad_cobs, bad_crc, bad_length,
  // bad_payload_len, unknown_type, overflow; link/names.h names them).
  uint32_t decode_errors[7];
  uint32_t heartbeats;
  uint32_t goal_sends;
  uint32_t commands;
  uint32_t retries;
  uint32_t timeouts;
  uint32_t nacks;           // ACK with status != OK
  uint32_t dup_acks;        // re-ACK of an already completed command (the body's de-dup at work)
  uint32_t unmatched_acks;
  uint32_t tx_dropped;      // frames not written: disconnected, or the device failed
  uint32_t tx_short;        // frames the device took only part of (TX buffer full); the body
                            // drops the damaged frame at the next delimiter
  uint32_t tx_deferred;     // frames not written because tx_free() could not take them whole;
                            // goals, HELLO_REQ and HEARTBEAT go out at a later poll
  uint32_t reconnects;
  uint32_t disconnects;
  uint32_t goals_refused;   // EVENT GOAL_REFUSED
  uint32_t goals_cleared;
  uint32_t hello_polls;

  uint32_t decode_error_total() const {
    uint32_t n = 0;
    for (uint32_t e : decode_errors) n += e;
    return n;
  }

  // The link's part of the LOOP record. The rest of it is the program's: its loop's times, its UART's errors.
  void to_loop(kilo_rec_loop_t* l) const {
    l->decode_errors = decode_error_total();
    l->crc_errors = decode_errors[KILO_FRAME_BAD_CRC];
    l->cobs_errors = decode_errors[KILO_FRAME_BAD_COBS];
    l->overflow_errors = decode_errors[KILO_FRAME_OVERFLOW];
    l->tx_deferred = tx_deferred;
    l->tx_short = tx_short;
  }
};

}  // namespace kilo

#endif
