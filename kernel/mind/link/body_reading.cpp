#include "link/body_reading.h"
#include "link/names.h"
#include "proto/kilo_names.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"

namespace kilo {

namespace {

const int16_t kSpecDefaults[KILO_PARAM_COUNT] = KILO_PARAM_DEFAULTS_INIT;

bool model_param(uint32_t id) { return id < 32 && ((KILO_PARAM_MODEL_MASK >> id) & 1u) != 0; }

}  // namespace

void BodyReading::restart() {
  step_ = kIdle;
  waiting_ = false;
  has_cal_ = false;
  off_default_ = 0;
  for (uint32_t i = 0; i < KILO_PARAM_COUNT; i++) got_[i] = false;
}

void BodyReading::poll(bool may_ask) {
  const BodyState& b = link_.state();
  if (step_ == kIdle) {
    // heard on this connection, our protocol, TELEMETRY coming: the body is up
    if (!b.has_hello || b.proto_ok != 1 || !b.has_telemetry || !link_.contact()) return;
    step_ = kSetStream;
  }
  if (step_ == kDone) return;
  uint64_t now = clock_.now_us();
  if (waiting_) {
    const Request& r = link_.req();
    if (link_.stats().commands != cmd_) {
      waiting_ = false;  // another request took the slot before we read the answer: ask again
    } else if (r.state == RequestState::Waiting) {
      return;
    } else {
      waiting_ = false;
      answered(r);
      step_++;
      if (step_ == kDone) {
        param_line();
        readings_++;
        return;
      }
    }
  }
  if (!may_ask || !link_.connected() || now - last_us_ < kTickUs) return;
  send(now);
}

bool BodyReading::send(uint64_t now) {
  uint8_t payload[3];
  uint8_t len = 0;
  uint8_t type;
  if (step_ == kSetStream) {
    type = KILO_MSG_SET_STREAM;
    payload[0] = KILO_TELEMETRY_DEFAULT_DIV;
    payload[1] = (uint8_t)num_.joints_div;
    payload[2] = (uint8_t)num_.imu_raw_div;
    len = 3;
  } else if (step_ == kCal) {
    type = KILO_MSG_CAL_GET;
  } else {
    type = KILO_MSG_PARAM_GET;
    payload[0] = (uint8_t)(step_ - kParam0);
    len = 1;
  }
  if (link_.req().state == RequestState::Waiting || !link_.request(type, payload, len)) return false;
  waiting_ = true;
  cmd_ = link_.stats().commands;
  last_us_ = now;
  return true;
}

// The board refused r, never answered it, or answered something else: the record, and the log's line of it.
void BodyReading::missing(const Request& r, uint32_t param) {
  const kilo_rec_board_ask_t a = {r.type, (uint8_t)(r.state == RequestState::Done ? 1 : 0), r.status, (uint8_t)param};
  if (events_ != nullptr) events_->board_ask(a);
  logf(log_, LogLevel::Warn, "board ask: %s param=%u answered=%u status=%s", msg_name(a.msg), (unsigned)a.param,
       (unsigned)a.answered, ack_status_name(a.status));
}

void BodyReading::answered(const Request& r) {
  bool ok = r.state == RequestState::Done && r.status == KILO_ACK_STATUS_OK;
  if (step_ == kSetStream) {
    if (!ok) missing(r);
    return;
  }
  if (step_ == kCal) {
    if (!ok || r.reply_len != sizeof cal_) {
      missing(r);
      return;
    }
    mem_copy(cal_, r.reply, sizeof cal_);
    has_cal_ = true;
    char line[kLogLineMax];
    size_t n = format(line, sizeof line, "body calibration (deg, joints 0-15):");
    for (int j = 0; j < 16 && n < sizeof line; j++) {
      char d[12];
      format_fixed(d, sizeof d, (int32_t)cal_[j] * 100 / 16, 2, true);
      n += format(line + n, sizeof line - n, " %s", d);
    }
    logf(log_, LogLevel::Info, "%s", line);
    return;
  }
  uint32_t id = (uint32_t)(step_ - kParam0);
  if (!ok || r.reply_len != sizeof(kilo_param_value_t)) {
    missing(r, id);
    return;
  }
  kilo_param_value_t v;
  mem_copy(&v, r.reply, sizeof v);
  if (v.id != id) {
    missing(r, id);
    return;
  }
  got_[id] = true;
  value_[id] = v.value;
  body_default_[id] = v.default_;
}

// One line for the params, and one more for each that is off the spec's default (a warning for a param the
// model reads from the spec: the body runs with another value than the one the mind plans with).
void BodyReading::param_line() {
  uint32_t read = 0;
  off_default_ = 0;
  for (uint32_t id = 0; id < KILO_PARAM_COUNT; id++) {
    if (!got_[id]) continue;
    read++;
    if (value_[id] == kSpecDefaults[id] && body_default_[id] == kSpecDefaults[id]) continue;
    off_default_++;
    const char* name = kilo_param_name(id);
    if (value_[id] == kSpecDefaults[id])  // the value is the spec's, the body's own default is not
      logf(log_, LogLevel::Warn, "body param %s is %d, the spec's default, but the body's default is %d: it runs "
           "another spec", name, (int)value_[id], (int)body_default_[id]);
    else if (model_param(id))
      logf(log_, LogLevel::Warn, "body param %s is %d %s, but the mind's model uses the spec's default %d: the body "
           "and the model disagree", name, (int)value_[id], kilo_param_unit(id), (int)kSpecDefaults[id]);
    else
      logf(log_, LogLevel::Info, "body param %s is %d %s (the spec's default %d)", name, (int)value_[id],
           kilo_param_unit(id), (int)kSpecDefaults[id]);
  }
  logf(log_, LogLevel::Info, "body params: %u of %u read, %u off the spec's default", (unsigned)read,
       (unsigned)KILO_PARAM_COUNT, (unsigned)off_default_);
}

}  // namespace kilo
