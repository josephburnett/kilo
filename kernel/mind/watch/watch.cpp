#include "watch/watch.h"
#include "record/recorder.h"
#include "util/fmt.h"

namespace kilo {
namespace watch {

void Watch::follow(bool fresh) {
  expected_ = Expected();
  residual_ = Residual();
  if (!fresh) return;
  judged_ = Judged();
  worst_ = Worst();
}

bool Watch::read(const At& at, int16_t roll, int16_t pitch) {
  if (path_.n == 0) return false;
  const uint64_t next = clock_.now_us() + 1000000u / KILO_TELEMETRY_DEFAULT_HZ;
  Expected e;
  Residual r;
  Judged j;
  if (!runner_.run<streams::PlayExpect>(at.tick, next, &e, path_, at, roll, pitch, expected_)) return false;
  expected_ = e;
  if (!e.any) return false;
  if (!runner_.run<streams::PlayResidual>(at.tick, next, &r, at, roll, pitch, expected_, residual_)) return false;
  residual_ = r;
  if (!runner_.run<streams::PlayJudge>(at.tick, next, &j, path_, at, roll, pitch, expected_, residual_, judged_)) return false;
  judged_ = j;
  n_++;
  row(at);
  bool counts = path_.move == KILO_WATCH_MOVE_PLAY && at.us >= path_.watch_from_us &&
                (path_.watch_until_us == 0 || at.us < path_.watch_until_us);
  for (int w = 0; counts && w < 2; w++) {
    int32_t d = r.off[w] < 0 ? -r.off[w] : r.off[w], m = worst_.off < 0 ? -worst_.off : worst_.off;
    if (!e.predicted[w] || (worst_.any && d <= m)) continue;
    worst_ = {true, r.off[w], (uint8_t)w, frame(), at.tick, at.us};
  }
  return true;
}

void Watch::row(const At& at) {
  if (n_rows_ == kRows) return;
  Row& w = rows_[n_rows_++];
  w = Row();
  w.e.tick = w.r.tick = w.j.tick = at.tick;
  w.e.at_ms = at.us / 1000u;
  w.e.move = path_.move;
  w.e.frame = frame();
  w.e.flags = (uint8_t)((expected_.predicted[kRoll] ? KILO_EXPECTED_FLAGS_ROLL : 0) |
                        (expected_.predicted[kPitch] ? KILO_EXPECTED_FLAGS_PITCH : 0));
  w.e.roll = expected_.at[kRoll];
  w.e.pitch = expected_.at[kPitch];
  auto rate = [](real v) { return (int16_t)(v > 32767 ? 32767 : v < -32767 ? -32767 : planner::round_i(v)); };
  auto ms = [](uint32_t us) { return (uint16_t)(us / 1000u > 65535u ? 65535u : us / 1000u); };
  w.r.roll = residual_.off[kRoll];
  w.r.pitch = residual_.off[kPitch];
  w.r.rate_roll = rate(residual_.rate[kRoll]);
  w.r.rate_pitch = rate(residual_.rate[kPitch]);
  w.r.growing_roll_ms = ms(residual_.growing_us[kRoll]);
  w.r.growing_pitch_ms = ms(residual_.growing_us[kPitch]);
  w.judged = judged_.flags != 0 || judged_.action != KILO_WATCH_ACTION_NONE;
  w.j.action = judged_.action;
  w.j.rule = judged_.rule;
  w.j.flags = judged_.flags;
  w.j.over = judged_.over;
  w.j.ahead_roll = judged_.ahead[kRoll];
  w.j.ahead_pitch = judged_.ahead[kPitch];
  w.j.room_roll = judged_.room[kRoll];
  w.j.room_pitch = judged_.room[kPitch];
}

void Watch::record(record::Recorder& rec) {
  while (const stream::Note* n = notes_.front()) {
    rec.typed(n->kind, n->data, n->len);
    notes_.pop();
  }
  if (notes_.lost() != lost_said_) {
    lost_said_ = notes_.lost();
    kilo_rec_shed_t s = {KILO_WALK_RECORD_TIMING, KILO_SHED_WHY_NOTES, 0, lost_said_};
    rec.typed(KILO_WALK_RECORD_SHED, &s, sizeof s);
  }
  for (uint32_t i = 0; i < n_rows_; i++) {
    const Row& w = rows_[i];
    rec.typed(KILO_WALK_RECORD_EXPECTED, &w.e, sizeof w.e);
    rec.typed(KILO_WALK_RECORD_RESIDUAL, &w.r, sizeof w.r);
    if (w.judged) rec.typed(KILO_WALK_RECORD_JUDGED, &w.j, sizeof w.j);
  }
  n_rows_ = 0;
}

const char* say(const Watch& w, char* buf, uint32_t cap) {
  const Judged& j = w.judged();
  const Residual& r = w.off();
  auto deg = [](char* b, real a16) {
    format_fixed(b, 12, planner::round_i(a16 * 10 / 16), 1);
    return b;
  };
  char a[12], b[12], c[12], d[12];
  const char* axis = j.axis == kRoll ? "roll" : "pitch";
  int n = (int)format(buf, cap, "OFF BALANCE at %u.%02u s in frame %u: the %s %s off at %s deg/s, ",
                      (unsigned)(r.us / 1000000u), (unsigned)(r.us / 10000u % 100u), (unsigned)w.frame(), axis,
                      deg(a, r.off[j.axis]), deg(b, r.rate[j.axis]));
  if (j.rule == KILO_WATCH_RULE_LOSING)
    format(buf + n, cap - n, "growing for %u ms against the board's correction",
           (unsigned)(r.growing_us[j.axis] / 1000u));
  else if (j.rule == KILO_WATCH_RULE_GET_UP_BAND)
    format(buf + n, cap - n, "past the get-up's band %s", deg(d, j.room[j.axis]));
  else
    format(buf + n, cap - n, "%s past in %u ms, its room %s%s", deg(c, j.ahead[j.axis]),
           (unsigned)(j.lead_us[j.axis] / 1000u), deg(d, j.room[j.axis]),
           j.flags & (j.axis == kRoll ? KILO_JUDGED_FLAGS_TAKES_ROLL : KILO_JUDGED_FLAGS_TAKES_PITCH) ? ", the board's" : "");
  return buf;
}

}  // namespace watch
}  // namespace kilo
