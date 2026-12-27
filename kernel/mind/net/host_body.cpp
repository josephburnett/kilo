// The host requests the mind relays to the body (host_server.h's header, the
// spec's CAL / CAL_STATUS, PARAM_GET / PARAM_VALUE): what the board was built
// with, read back from it. One request at a time, through the link's one
// command slot: CAL_GET answers CAL_VALUES, PARAM_GET answers PARAM_VALUE.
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

}  // namespace

// CAL (no payload) or PARAM_GET (pid).
void HostServer::relay_request(uint32_t i, uint8_t seq, uint8_t type, uint8_t pid) {
  if (flashing()) return result(i, seq, type, KILO_HOST_RESULT_CODE_FLASHING, "the body is being flashed");
  if (updating()) return result(i, seq, type, KILO_HOST_RESULT_CODE_UPDATING, "the kernel is being updated");
  if (!link_.connected() || !link_.state().has_hello || link_.state().proto_ok == 0)
    return result(i, seq, type, KILO_HOST_RESULT_CODE_NO_BODY, "no body to ask (no HELLO yet)");
  if (relay_.step != RelayStep::None)
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BUSY, "another calibration or param request is in flight");
  relay_.client = (int32_t)i;
  relay_.seq = seq;
  relay_.request = type;
  relay_.pid = pid;
  relay_.step = RelayStep::Ask;
  relay_.deadline_us = clock_.now_us() + kSlotWaitUs;
  relay_step(clock_.now_us());
}

void HostServer::relay_fail(uint8_t code, const char* why) {
  if (relay_.request == KILO_HOST_MSG_CAL)
    logf(log_, LogLevel::Warn, "host: calibration get failed: %s", why);
  else
    logf(log_, LogLevel::Warn, "host: param get %s (id %u) failed: %s", kilo_param_name(relay_.pid),
         (unsigned)relay_.pid, why);
  if (relay_.client >= 0 && clients_[relay_.client].open)
    result((uint32_t)relay_.client, relay_.seq, relay_.request, code, why);
  relay_.step = RelayStep::None;
  relay_.client = -1;
}

void HostServer::collect() { relay_step(clock_.now_us()); }

void HostServer::relay_step(uint64_t now) {
  if (relay_.step == RelayStep::None) return;
  if (!link_.connected() || link_paused()) return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, "the link went away");
  const Request& r = link_.req();
  const bool cal = relay_.request == KILO_HOST_MSG_CAL;
  const uint8_t query = cal ? KILO_MSG_CAL_GET : KILO_MSG_PARAM_GET;
  if (relay_.step == RelayStep::Ask) {
    if (r.state != RequestState::Waiting && link_.request(query, &relay_.pid, cal ? 0 : 1))
      relay_.step = RelayStep::Wait;
    else if (now >= relay_.deadline_us)
      relay_fail(KILO_HOST_RESULT_CODE_BUSY, "the body's command slot stayed busy");
    return;
  }
  // by type: a query's retries take fresh seqs, and nobody can request at all while ours waits (collect()
  // takes the answer before anyone could)
  if (r.type != query) return relay_fail(KILO_HOST_RESULT_CODE_BUSY, "the command slot was taken");
  if (r.state == RequestState::Waiting) return;
  char why[64];
  if (r.state == RequestState::TimedOut) {
    format(why, sizeof why, "the body did not answer %s", msg_name(query));
    return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, why);
  }
  if (!cal && r.status == KILO_ACK_STATUS_BAD_ARG) {
    format(why, sizeof why, "the body has no param id %u", (unsigned)relay_.pid);
    return relay_fail(KILO_HOST_RESULT_CODE_BAD_ARG, why);
  }
  if (r.status != KILO_ACK_STATUS_OK || r.reply_len != (cal ? sizeof(kilo_cal_values_t) : sizeof(kilo_param_value_t))) {
    format(why, sizeof why, "no %s from the body", cal ? "CAL_VALUES" : "PARAM_VALUE");
    return relay_fail(KILO_HOST_RESULT_CODE_NO_BODY, why);
  }
  if (relay_.client >= 0 && clients_[relay_.client].open) {
    if (cal) {
      kilo_host_cal_status_t st;
      mem_copy(st.offset, r.reply, sizeof st.offset);
      reply((uint32_t)relay_.client, relay_.seq, &st, sizeof st, KILO_HOST_MSG_CAL_STATUS);
    } else {
      kilo_param_value_t v;
      mem_copy(&v, r.reply, sizeof v);
      kilo_host_param_value_t out = {v.id, v.value, v.min, v.max, v.default_};
      reply((uint32_t)relay_.client, relay_.seq, &out, sizeof out, KILO_HOST_MSG_PARAM_VALUE);
    }
  }
  relay_.step = RelayStep::None;
  relay_.client = -1;
}

}  // namespace kilo
