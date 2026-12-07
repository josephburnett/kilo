// The host requests the mind relays to the body (host_server.h's header, the
// spec's CAL / CAL_STATUS, PARAM_GET / PARAM_VALUE, PARAM_SET). The body
// keeps the calibration and the live params; the mind only relays, one
// request at a time, through the link's one command slot:
//
//   Before    PARAM_SET: PARAM_GET first, for the value before (the log's
//             OLD, and the range the body checks against)
//   Send      the body command (CAL_SET, CAL_SAVE, CAL_REVERT, PARAM_SET)
//   Wait      its ACK; a save (CAL SAVE, PARAM_SET persist) then waits for
//             EEPROM_SAVED (Saved), at most host.save_wait_ms
//   Get       the query that answers the client (CAL_GET -> CAL_STATUS,
//             PARAM_GET -> PARAM_VALUE, or for PARAM_SET the value after
//             -> RESULT OK "NAME OLD -> NEW")
//
// The body: CAL_GET answers CAL_VALUES; CAL_SET changes one offset in RAM,
// and every pulse uses it from the next tick, so a held pose moves at once;
// CAL_SAVE writes the config slot to the EEPROM (EVENT EEPROM_SAVED when
// written); CAL_REVERT reloads the slot. PARAM_GET answers PARAM_VALUE (the
// value, min, max, default); PARAM_SET checks min..max (BAD_ARG outside) and
// sets the RAM value, and with persist also writes the config slot.
//
// The slot keeps one answer until the next request, and the mind's other
// users (the trick player, the walker's SET_STREAM, STATS) ask in the same
// pass after link.poll(), so the answer is taken in collect(), right after
// link.poll(). A slot that stays busy for 2 s, or a body that does not
// answer (the link's own retries and timeout), fails the request.
#include "link/names.h"
#include "net/host_server.h"
#include "proto/kilo_names.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"

namespace kilo {

namespace {

constexpr uint64_t kSlotWaitUs = 2000000;  // the command slot busy this long: BUSY
constexpr uint64_t kSaveWaitUs = KILO_HOST_SAVE_WAIT_MS * 1000u;
constexpr int16_t kOffsetMax = 400;  // the body's CAL_SET range, +-25 deg (a16)

const char* op_name(uint8_t op) {
  switch (op) {
    case KILO_CAL_OP_SET: return "set";
    case KILO_CAL_OP_SAVE: return "save";
    case KILO_CAL_OP_REVERT: return "revert";
    default: return "get";
  }
}

// "+8.50": an a16 angle in degrees, two decimals.
void deg(char* out, uint32_t n, int16_t a16) {
  format_fixed(out, n, (int32_t)a16 * 100 / 16, 2, true);
}

bool model_param(uint8_t id) { return id < 32 && ((KILO_PARAM_MODEL_MASK >> id) & 1u) != 0; }

}  // namespace

// The checks every relayed request shares; true: refused (answered).
bool HostServer::relay_refused(uint32_t i, uint8_t seq, uint8_t type) {
  if (bridge_) return result(i, seq, type, KILO_HOST_RESULT_CODE_BRIDGED, "the bridge is open"), true;
  if (flashing()) return result(i, seq, type, KILO_HOST_RESULT_CODE_FLASHING, "the body is being flashed"), true;
  if (updating()) return result(i, seq, type, KILO_HOST_RESULT_CODE_UPDATING, "the kernel is being updated"), true;
  if (!link_.connected() || !link_.state().has_hello || link_.state().proto_ok == 0)
    return result(i, seq, type, KILO_HOST_RESULT_CODE_NO_BODY, "no body to ask (no HELLO yet)"), true;
  if (relay_.step != RelayStep::None)
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BUSY, "another calibration or param request is in flight"),
           true;
  return false;
}

void HostServer::relay_start(uint32_t i, uint8_t seq, uint8_t type, RelayStep first) {
  relay_.client = (int32_t)i;
  relay_.seq = seq;
  relay_.request = type;
  relay_.step = first;
  relay_.saved = false;
  relay_.deadline_us = clock_.now_us() + kSlotWaitUs;
  relay_step(clock_.now_us());
}

void HostServer::cal_request(uint32_t i, uint8_t seq, const uint8_t* p) {
  const uint8_t type = KILO_HOST_MSG_CAL;
  kilo_host_cal_t q;
  mem_copy(&q, p, sizeof q);
  if (q.op > KILO_CAL_OP_REVERT) return result(i, seq, type, KILO_HOST_RESULT_CODE_BAD_ARG, "op: 0 get, 1 set, 2 save, 3 revert");
  if (q.op == KILO_CAL_OP_SET && q.joint >= KILO_CHANNEL_COUNT)
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BAD_ARG, "joint: 0..15");
  if (q.op == KILO_CAL_OP_SET && (q.offset_a16 < -kOffsetMax || q.offset_a16 > kOffsetMax))
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BAD_ARG,
                  "offset outside -25..+25 deg (the body's CAL_SET range)");
  if (q.op != KILO_CAL_OP_GET) {
    const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
    bool calib = g != nullptr && g->len >= 2 && g->payload[1] == KILO_POSTURE_CALIB;
    if (controller_ != (int32_t)i && !calib)
      return result(i, seq, type, KILO_HOST_RESULT_CODE_NOT_CONTROLLER,
                    "take control, or hold the calibration posture (kilo posture calib --host)");
    const char* why = change_gate_ != nullptr ? change_gate_->change_refusal() : nullptr;
    if (why != nullptr) return result(i, seq, type, KILO_HOST_RESULT_CODE_BUSY, why);
  }
  if (relay_refused(i, seq, type)) return;
  relay_.op = q.op;
  relay_.joint = q.joint;
  relay_.offset_a16 = q.offset_a16;
  if (q.op == KILO_CAL_OP_SET) {
    char d[16];
    deg(d, sizeof d, q.offset_a16);
    logf(log_, LogLevel::Info, "host: client %d: calibration joint %u offset %s deg", (int)i, (unsigned)q.joint, d);
  } else if (q.op != KILO_CAL_OP_GET) {
    logf(log_, LogLevel::Info, "host: client %d: calibration %s", (int)i, op_name(q.op));
  }
  relay_start(i, seq, type, q.op == KILO_CAL_OP_GET ? RelayStep::Get : RelayStep::Send);
}

void HostServer::param_get(uint32_t i, uint8_t seq, const uint8_t* p) {
  if (relay_refused(i, seq, KILO_HOST_MSG_PARAM_GET)) return;
  relay_.pid = p[0];
  relay_start(i, seq, KILO_HOST_MSG_PARAM_GET, RelayStep::Get);
}

void HostServer::param_set(uint32_t i, uint8_t seq, const uint8_t* p) {
  const uint8_t type = KILO_HOST_MSG_PARAM_SET;
  kilo_host_param_set_t q;
  mem_copy(&q, p, sizeof q);
  if (controller_ != (int32_t)i) return result(i, seq, type, KILO_HOST_RESULT_CODE_NOT_CONTROLLER, "take control first");
  if (q.persist > 1) return result(i, seq, type, KILO_HOST_RESULT_CODE_BAD_ARG, "persist: 0 or 1");
  const char* why = change_gate_ != nullptr ? change_gate_->change_refusal() : nullptr;
  if (why != nullptr) return result(i, seq, type, KILO_HOST_RESULT_CODE_BUSY, why);
  if (relay_refused(i, seq, type)) return;
  relay_.pid = q.id;
  relay_.value = q.value;
  relay_.persist = q.persist != 0;
  mem_zero(&relay_.before, sizeof relay_.before);
  logf(log_, LogLevel::Info, "host: client %d: param %s (id %u) to %d%s", (int)i, kilo_param_name(q.id),
       (unsigned)q.id, (int)q.value, q.persist ? ", to be saved" : "");
  relay_start(i, seq, type, RelayStep::Before);
}

const char* HostServer::relay_what() const {
  if (relay_.request == KILO_HOST_MSG_CAL) return "calibration";
  return relay_.request == KILO_HOST_MSG_PARAM_SET ? "param set" : "param get";
}

void HostServer::relay_fail(uint8_t code, const char* why) {
  if (relay_.request == KILO_HOST_MSG_CAL)
    logf(log_, LogLevel::Warn, "host: calibration %s failed: %s", op_name(relay_.op), why);
  else
    logf(log_, LogLevel::Warn, "host: %s %s (id %u) failed: %s", relay_what(), kilo_param_name(relay_.pid),
         (unsigned)relay_.pid, why);
  if (relay_.client >= 0 && clients_[relay_.client].open)
    result((uint32_t)relay_.client, relay_.seq, relay_.request, code, why);
  relay_.step = RelayStep::None;
  relay_.client = -1;
}

void HostServer::on_body_event(const kilo_event_t& e) {
  // (it may come in the same link.poll() as the command's ACK, before collect() has seen the ACK)
  if (e.code != KILO_EVENT_EEPROM_SAVED || !relay_saves()) return;
  if (relay_.step != RelayStep::Wait && relay_.step != RelayStep::Saved) return;
  relay_.saved = true;
  if (relay_.step == RelayStep::Saved) {
    relay_.step = RelayStep::Get;
    relay_.deadline_us = clock_.now_us() + kSlotWaitUs;
  }
}

bool HostServer::relay_saves() const {
  if (relay_.request == KILO_HOST_MSG_CAL) return relay_.op == KILO_CAL_OP_SAVE;
  return relay_.request == KILO_HOST_MSG_PARAM_SET && relay_.persist;
}

void HostServer::collect() { relay_step(clock_.now_us()); }

// The body command a step sends: its type, payload and length.
uint8_t HostServer::relay_command(uint8_t* payload, uint8_t* len) const {
  *len = 0;
  const bool cal = relay_.request == KILO_HOST_MSG_CAL;
  if (relay_.step == RelayStep::Before || relay_.step == RelayStep::Get) {
    if (cal) return KILO_MSG_CAL_GET;
    payload[0] = relay_.pid;
    *len = 1;
    return KILO_MSG_PARAM_GET;
  }
  if (!cal) {  // Send, PARAM_SET
    kilo_param_set_t c = {relay_.pid, relay_.value, (uint8_t)(relay_.persist ? 1 : 0)};
    mem_copy(payload, &c, sizeof c);
    *len = sizeof c;
    return KILO_MSG_PARAM_SET;
  }
  if (relay_.op == KILO_CAL_OP_SET) {
    kilo_cal_set_t c = {relay_.joint, relay_.offset_a16};
    mem_copy(payload, &c, sizeof c);
    *len = sizeof c;
    return KILO_MSG_CAL_SET;
  }
  return relay_.op == KILO_CAL_OP_SAVE ? KILO_MSG_CAL_SAVE : KILO_MSG_CAL_REVERT;
}

void HostServer::relay_step(uint64_t now) {
  if (relay_.step == RelayStep::None) return;
  if (!link_.connected() || bridge_ || link_paused()) return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, "the link went away");
  const Request& r = link_.req();
  // by type: a query's retries take fresh seqs, and nobody else sends CAL_* or PARAM_* (or can
  // request at all while ours waits; collect() takes the answer before anyone could)
  bool ours = r.type == relay_.req_type;
  const bool cal = relay_.request == KILO_HOST_MSG_CAL;
  char why[64];
  switch (relay_.step) {
    case RelayStep::Before:
    case RelayStep::Send:
    case RelayStep::Get: {
      uint8_t payload[KILO_MAX_PAYLOAD];
      uint8_t len = 0;
      uint8_t t = relay_command(payload, &len);
      if (r.state == RequestState::Waiting || !link_.request(t, payload, len)) {
        if (now >= relay_.deadline_us) relay_fail(KILO_HOST_RESULT_CODE_BUSY, "the body's command slot stayed busy");
        return;
      }
      relay_.req_type = t;
      relay_.req_seq = link_.req().seq;
      relay_.step = relay_.step == RelayStep::Before ? RelayStep::BeforeWait
                    : relay_.step == RelayStep::Send ? RelayStep::Wait
                                                     : RelayStep::GetWait;
      return;
    }
    case RelayStep::BeforeWait:
      if (!ours) return relay_fail(KILO_HOST_RESULT_CODE_BUSY, "the command slot was taken");
      if (r.state == RequestState::Waiting) return;
      if (r.state == RequestState::TimedOut) return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, "the body did not answer PARAM_GET");
      if (r.status == KILO_ACK_STATUS_BAD_ARG) {
        format(why, sizeof why, "the body has no param id %u", (unsigned)relay_.pid);
        return relay_fail(KILO_HOST_RESULT_CODE_BAD_ARG, why);
      }
      if (r.status != KILO_ACK_STATUS_OK || r.reply_len != sizeof(kilo_param_value_t))
        return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, "no PARAM_VALUE from the body");
      mem_copy(&relay_.before, r.reply, sizeof relay_.before);
      relay_.step = RelayStep::Send;
      relay_.deadline_us = now + kSlotWaitUs;
      return;
    case RelayStep::Wait:
      if (!ours) return relay_fail(KILO_HOST_RESULT_CODE_BUSY, "the command slot was taken");
      if (r.state == RequestState::Waiting) return;
      if (r.state == RequestState::TimedOut) return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, "the body did not answer");
      if (r.status != KILO_ACK_STATUS_OK) {
        if (!cal && r.status == KILO_ACK_STATUS_BAD_ARG)  // the body's range: the one PARAM_GET reported
          format(why, sizeof why, "the body refused: %s is %d..%d %s", kilo_param_name(relay_.pid),
                 (int)relay_.before.min, (int)relay_.before.max, kilo_param_unit(relay_.pid));
        else
          format(why, sizeof why, "the body refused %s: %s", msg_name(relay_.req_type), ack_status_name(r.status));
        return relay_fail(r.status == KILO_ACK_STATUS_EEPROM_BUSY ? KILO_HOST_RESULT_CODE_BUSY : KILO_HOST_RESULT_CODE_BAD_ARG,
                          why);
      }
      relay_.step = relay_saves() && !relay_.saved ? RelayStep::Saved : RelayStep::Get;
      relay_.deadline_us = now + (relay_.step == RelayStep::Saved ? kSaveWaitUs : kSlotWaitUs);
      return;
    case RelayStep::Saved:
      if (now < relay_.deadline_us) return;
      logf(log_, LogLevel::Warn, "host: %s save: no EEPROM_SAVED within %u ms (queued only)", relay_what(),
           (unsigned)KILO_HOST_SAVE_WAIT_MS);
      relay_.step = RelayStep::Get;
      relay_.deadline_us = now + kSlotWaitUs;
      return;
    case RelayStep::GetWait: {
      if (!ours) return relay_fail(KILO_HOST_RESULT_CODE_BUSY, "the command slot was taken");
      if (r.state == RequestState::Waiting) return;
      if (r.state == RequestState::TimedOut) {
        format(why, sizeof why, "the body did not answer %s", msg_name(relay_.req_type));
        return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, why);
      }
      if (!cal && relay_.request == KILO_HOST_MSG_PARAM_GET && r.status == KILO_ACK_STATUS_BAD_ARG) {
        format(why, sizeof why, "the body has no param id %u", (unsigned)relay_.pid);
        return relay_fail(KILO_HOST_RESULT_CODE_BAD_ARG, why);
      }
      uint32_t want = cal ? sizeof(kilo_cal_values_t) : sizeof(kilo_param_value_t);
      if (r.status != KILO_ACK_STATUS_OK || r.reply_len != want) {
        format(why, sizeof why, "no %s from the body", cal ? "CAL_VALUES" : "PARAM_VALUE");
        return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, why);
      }
      relay_answer(r);
      relay_.step = RelayStep::None;
      relay_.client = -1;
      return;
    }
    case RelayStep::None:
      return;
  }
}

void HostServer::relay_answer(const Request& r) {
  const bool to_client = relay_.client >= 0 && clients_[relay_.client].open;
  const uint32_t c = (uint32_t)relay_.client;
  if (relay_.request == KILO_HOST_MSG_CAL) {
    kilo_host_cal_status_t st;
    mem_zero(&st, sizeof st);
    st.op = relay_.op;
    st.saved = relay_.saved ? 1 : 0;
    mem_copy(st.offset, r.reply, sizeof st.offset);
    if (relay_.op == KILO_CAL_OP_SAVE)
      logf(log_, LogLevel::Info, "host: calibration saved%s", relay_.saved ? " (EEPROM_SAVED)" : " (queued, not confirmed)");
    if (to_client) reply(c, relay_.seq, &st, sizeof st, KILO_HOST_MSG_CAL_STATUS);
    return;
  }
  kilo_param_value_t v;
  mem_copy(&v, r.reply, sizeof v);
  if (relay_.request == KILO_HOST_MSG_PARAM_GET) {
    kilo_host_param_value_t out = {v.id, v.value, v.min, v.max, v.default_};
    if (to_client) reply(c, relay_.seq, &out, sizeof out, KILO_HOST_MSG_PARAM_VALUE);
    return;
  }
  // PARAM_SET: the value before and after, as the body reported them, in the log and the answer.
  const char* name = kilo_param_name(v.id);
  const char* saved = !relay_.persist ? "" : relay_.saved ? ", saved" : ", save not confirmed";
  logf(log_, LogLevel::Info, "host: param %s (id %u) %d -> %d %s%s", name, (unsigned)v.id, (int)relay_.before.value,
       (int)v.value, kilo_param_unit(v.id), relay_.persist ? (relay_.saved ? ", saved to the EEPROM" : ", save not confirmed") : ", RAM only");
  if (model_param(v.id) && v.value != v.default_)
    logf(log_, LogLevel::Warn,
         "host: param %s is %d on the body, but the mind's model uses its default %d: the body and the model disagree",
         name, (int)v.value, (int)v.default_);
  char text[64];
  format(text, sizeof text, "%s %d -> %d%s", name, (int)relay_.before.value, (int)v.value, saved);
  if (to_client) result(c, relay_.seq, KILO_HOST_MSG_PARAM_SET, KILO_HOST_RESULT_CODE_OK, text);
}

}  // namespace kilo
