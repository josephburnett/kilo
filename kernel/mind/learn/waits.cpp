#include "learn/waits.h"

namespace kilo {
namespace learn {

using recording::At;
using recording::Item;
using recording::kNoTime;
using recording::Recording;

namespace {
constexpr int64_t kReadingUs = 2 * KILO_TELEMETRY_DEFAULT_DIV * KILO_TICK_MS * 1000;  // a reading comes twice as often as this at least
// Times from a start to the end it waits for: a start not ended before the next one counts from the later.
class Pairs {
 public:
  explicit Pairs(Values* to) : to_(to) {}
  void start(int64_t t) { from_ = t; }
  void end(int64_t t) {
    if (from_ != kNoTime) to_->push_back((double)(t - from_) / 1000);
    from_ = kNoTime;
  }
  void forget() { from_ = kNoTime; }
  bool open() const { return from_ != kNoTime; }

 private:
  Values* to_;
  int64_t from_ = kNoTime;
};
}  // namespace

std::map<std::string, Values> waited(const Recording& r) {
  std::map<std::string, Values> out;
  Pairs hello(&out["loops.link.hello_answer_ms"]), silence(&out["params.wd_stop_ms"]), rate(&out["loops.feed.stream_rate_ms"]),
      enter(&out["loops.feed.enter_ms"]), leave(&out["loops.feed.walk_handover_ms"]);
  int64_t sent_us = kNoTime;
  int heard = 0;         // readings of the board since the last frame sent
  bool streams = false;  // as its last reading says
  for (const Item& i : r.items()) {
    if ((i.flags & Item::kOld) != 0) continue;  // (protocol 2's frames are other ones)
    if (i.kind == KILO_WALK_RECORD_TX) {
      // (the board not heard all along: nothing was up that the mind could be silent to)
      if (heard > 0 && i.t_us - sent_us <= heard * kReadingUs) silence.end(i.t_us);
      silence.start(i.t_us);
      sent_us = i.t_us, heard = 0;
      if (i.msg == KILO_MSG_HELLO_REQ) hello.start(i.t_us);
      if (i.msg == KILO_MSG_SET_STREAM) rate.start(i.t_us);
      if (i.msg == KILO_MSG_POSE && !streams && !enter.open()) enter.start(i.t_us);
      if (i.msg == KILO_MSG_SET_POSTURE && streams && !leave.open() && r.as<kilo_set_posture_t>(i).posture == KILO_POSTURE_STANCE) leave.start(i.t_us);
    } else if (i.kind == KILO_WALK_RECORD_RX) {
      if (i.msg == KILO_MSG_HELLO) {  // (a restart: what was asked before it is not answered)
        hello.end(i.t_us);
        enter.forget(), leave.forget(), rate.forget();
        streams = false;
      }
      if (i.msg == KILO_MSG_ACK && r.as<kilo_ack_t>(i).type == KILO_MSG_SET_STREAM) rate.end(i.t_us);
      if (i.msg == KILO_MSG_ACK && r.as<kilo_ack_t>(i).type == KILO_MSG_POSE) enter.forget();  // (refused)
      if (i.msg == KILO_MSG_TELEMETRY) {
        heard++;
        streams = r.as<kilo_telemetry_t>(i).mode == KILO_MODE_STREAM;
        (streams ? enter : leave).end(i.t_us);
      }
    }
  }
  for (const recording::Play& p : recording::plays(r)) {
    if (p.begin_us != kNoTime && p.play_us != kNoTime && p.run != 0) out["loops.feed.play_start_ms"].push_back((double)(p.play_us - p.begin_us) / 1000);
    if (p.stop_us != kNoTime && p.end_us != kNoTime) out["loops.remote.trick_stop_ms"].push_back((double)(p.end_us - p.stop_us) / 1000);
  }
  return out;
}

}  // namespace learn
}  // namespace kilo
