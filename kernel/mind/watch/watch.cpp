#include "watch/watch.h"
#include "record/recorder.h"
#include "util/fmt.h"
#include "watch/records.h"

namespace kilo {
namespace watch {

void Watch::follow(bool fresh) {
  expected_ = Expected();
  residual_ = Residual();
  if (rec_ != nullptr && path_.n > 0) {
    const kilo_rec_path_t p = path_record(path_, fresh);
    rec_->typed(KILO_WALK_RECORD_PATH, &p, sizeof p);
    for (uint8_t i = 0; i < path_.n; i++) {
      const kilo_rec_way_t w = way_record(path_, i);
      rec_->typed(KILO_WALK_RECORD_WAY, &w, sizeof w);
    }
  }
  if (!fresh) return;
  judged_ = Judged();
  worst_ = Worst();
}

bool Watch::read(const At& at, const kilo_telemetry_t& t) {
  if (path_.n == 0 || !believed_) return false;
  state::Reading reading;
  reading.at_us = clock_.now_us();
  reading.count = n_ + 1;
  reading.t = t;
  const uint64_t next = reading.at_us + 1000000u / KILO_TELEMETRY_DEFAULT_HZ;
  Expected e;
  Residual r;
  Judged j;
  if (!runner_.run<streams::PlayExpect>(at.tick, next, &e, path_, at, reading, expected_)) return false;
  expected_ = e;
  if (!e.any) return false;
  if (!runner_.run<streams::PlayResidual>(at.tick, next, &r, at, reading, expected_, residual_)) return false;
  residual_ = r;
  if (!runner_.run<streams::PlayJudge>(at.tick, next, &j, path_, at, reading, expected_, residual_, judged_)) return false;
  judged_ = j;
  n_++;
  if (rec_ != nullptr) {
    const kilo_rec_expected_t e_rec = expected_record(path_, at, e);
    rec_->typed(KILO_WALK_RECORD_EXPECTED, &e_rec, sizeof e_rec);
    const kilo_rec_residual_t r_rec = residual_record(at, r);
    rec_->typed(KILO_WALK_RECORD_RESIDUAL, &r_rec, sizeof r_rec);
    if (says_something(j)) {
      const kilo_rec_judged_t j_rec = judged_record(at, j);
      rec_->typed(KILO_WALK_RECORD_JUDGED, &j_rec, sizeof j_rec);
    }
  }
  bool counts = path_.move == KILO_WATCH_MOVE_PLAY && at.us() >= path_.watch_from_us &&
                (path_.watch_until_us == 0 || at.us() < path_.watch_until_us);
  for (int w = 0; counts && w < 2; w++) {
    int32_t d = r.off[w] < 0 ? -r.off[w] : r.off[w], m = worst_.off < 0 ? -worst_.off : worst_.off;
    if (!e.predicted[w] || (worst_.any && d <= m)) continue;
    worst_ = {true, r.off[w], (uint8_t)w, frame(), at.tick, at.us()};
  }
  return true;
}

void Watch::aside(const At& at, const kilo_telemetry_t& t) {
  if (path_.n == 0 || !believed_) return;
  state::Reading reading;
  reading.t = t;
  Expected e;
  Residual r;
  runner_.run<streams::PlayExpect>(at.tick, 0, &e, path_, at, reading, expected_);
  if (!e.any) return;
  runner_.run<streams::PlayResidual>(at.tick, 0, &r, at, reading, e, residual_);
  if (rec_ == nullptr) return;
  kilo_rec_expected_t e_rec = expected_record(path_, at, e);
  e_rec.flags |= KILO_EXPECTED_FLAGS_ASIDE;
  rec_->typed(KILO_WALK_RECORD_EXPECTED, &e_rec, sizeof e_rec);
  const kilo_rec_residual_t r_rec = residual_record(at, r);
  rec_->typed(KILO_WALK_RECORD_RESIDUAL, &r_rec, sizeof r_rec);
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
    format(buf + n, cap - n, "%s farther in the time the board's correction takes", deg(c, r.grown[j.axis]));
  else if (j.rule == KILO_WATCH_RULE_NOT_UP)
    format(buf + n, cap - n, "he did not rise off his front feet");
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
