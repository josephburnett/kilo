#include "power/battery.h"
#include "proto/kilo_protocol.h"
#include "remote/keys.h"
#include "state/kilo.h"
#include "tricks/model.h"
#include "util/fmt.h"
#include "util/str.h"

namespace kilo {
namespace power {

namespace {
#if KILO_BATTERY_MOVE_COUNT > 0
constexpr MoveLimit kMoves[KILO_BATTERY_MOVE_COUNT] = KILO_BATTERY_MOVES_INIT;
#else
constexpr const MoveLimit* kMoves = nullptr;
#endif
}  // namespace

MoveTable spec_moves() { return MoveTable{kMoves, KILO_BATTERY_MOVE_COUNT}; }

uint16_t move_min_mv(const MoveTable& table, uint16_t empty_mv, const char* move, uint16_t design, uint16_t* plays) {
  uint16_t limit = table.unrun_mv, of = 0;
  for (uint32_t i = 0; table.moves != nullptr && move != nullptr && i < table.n; i++) {
    if (str_eq(table.moves[i].name, move) && table.moves[i].design == design) {
      limit = table.moves[i].limit_mv;
      of = table.moves[i].plays;
      break;
    }
  }
  if (plays != nullptr) *plays = of;
  return limit > empty_mv ? limit : empty_mv;
}

uint16_t keys_need_mv(const MoveTable& table, uint16_t empty_mv) {
  uint16_t need = empty_mv;
  for (const remote::Key& k : remote::kKeyTable) {
    const char* move = remote::key_move(k);
    if (move == nullptr) continue;
    uint16_t m = move_min_mv(table, empty_mv, move, tricks::move_design(move));
    if (m > need) need = m;
  }
  return need;
}

BatteryMarks battery_marks(const ModelNumbers& n, const MoveTable& table) {
  BatteryMarks m;
  m.empty_mv = (uint16_t)n.battery.curve_mv[0];
  m.need_mv = keys_need_mv(table, m.empty_mv);
  m.tired_mv = (uint16_t)(m.need_mv + n.battery.tired_margin_mv);
  m.clear_mv = (uint16_t)(m.tired_mv + n.battery.tired_clear_mv);
  m.flash_min_mv = (uint16_t)n.battery.flash_min_mv;
  m.measure_min_mv = (uint16_t)n.battery.measure_min_mv;
  return m;
}

bool tired(bool was, bool low_mode, bool has, uint16_t rested_mv, const BatteryMarks& m) {
  if (low_mode) return true;
  if (!has) return false;
  return rested_mv < (was ? m.clear_mv : m.tired_mv);
}

void battery_refusal(char* out, uint32_t cap, uint16_t mv, bool at_rest, uint16_t need, uint16_t plays) {
  if (plays == 0)
    format(out, cap, "battery %u mV%s (needs %u: no play on this pack)", (unsigned)mv, at_rest ? " at rest" : "",
           (unsigned)need);
  else
    format(out, cap, "battery %u mV%s (needs %u: %u play%s on this pack)", (unsigned)mv,
           at_rest ? " at rest" : "", (unsigned)need, (unsigned)plays, plays == 1 ? "" : "s");
}

const BatteryTrend::Sample& BatteryTrend::sample(uint32_t i) const { return ring_[(head_ + i) % kSamples]; }

void BatteryTrend::add(uint64_t now_us, uint16_t mv, uint8_t state) {
  if (mv == 0) return;
  if (bucket_end_us_ != 0 && (now_us >= bucket_end_us_ || state != bucket_state_)) {
    if (bucket_n_ != 0 && now_us >= bucket_end_us_) {  // a full bucket: one sample (a cut-short one is dropped)
      Sample s = {(uint32_t)(bucket_end_us_ / 1000000u), (uint16_t)(bucket_sum_ / bucket_n_), bucket_state_};
      if (n_ < kSamples) ring_[(head_ + n_++) % kSamples] = s;
      else {
        ring_[head_] = s;
        head_ = (head_ + 1) % kSamples;
      }
    }
    bucket_end_us_ = 0;
  }
  if (bucket_end_us_ == 0) {
    bucket_end_us_ = now_us + kBucketUs;
    bucket_sum_ = 0;
    bucket_n_ = 0;
    bucket_state_ = state;
  }
  bucket_sum_ += mv;
  bucket_n_++;
}

int32_t BatteryTrend::slope(uint32_t from_s, uint32_t to_s, bool any_state, uint8_t state) const {
  // least squares on (t, mv), t relative to from_s (in doubles: no libm needed)
  double n = 0, st = 0, sm = 0, stt = 0, stm = 0;
  for (uint32_t i = 0; i < n_; i++) {
    const Sample& s = sample(i);
    if (s.t_s < from_s || s.t_s > to_s || (!any_state && s.state != state)) continue;
    double t = (double)(s.t_s - from_s), m = (double)s.mv;
    n += 1;
    st += t;
    sm += m;
    stt += t * t;
    stm += t * m;
  }
  if (n < kMinSamples) return kNoTrend;
  double d = n * stt - st * st;
  if (d <= 0) return kNoTrend;
  double per_s = (n * stm - st * sm) / d;
  double x10 = per_s * 600.0;  // mV/s -> mV/min x 10
  return (int32_t)(x10 < 0 ? x10 - 0.5 : x10 + 0.5);
}

int32_t BatteryTrend::trend(uint64_t now_us, uint32_t window_s) const {
  uint32_t now_s = (uint32_t)(now_us / 1000000u);
  return slope(now_s > window_s ? now_s - window_s : 0, now_s, true, 0);
}

int32_t BatteryTrend::segment_trend() const {
  return slope(cur_start_s_ + (uint32_t)(kSettleUs / 1000000u), 0xFFFFFFFFu, false, cur_state_);
}

void BatteryTrend::state_changed(uint64_t now_us, uint8_t state) {
  uint32_t now_s = (uint32_t)(now_us / 1000000u);
  Segment g = {cur_state_, cur_start_s_, now_s, 0, 0, segment_trend()};
  for (uint32_t i = 0; i < n_; i++) {  // the segment's first and last sample
    const Sample& s = sample(i);
    if (s.t_s < cur_start_s_ || s.state != cur_state_) continue;
    if (g.first_mv == 0) g.first_mv = s.mv;
    g.last_mv = s.mv;
  }
  for (uint32_t i = (n_seg_ < kSegments ? n_seg_ : kSegments - 1); i > 0; i--) seg_[i] = seg_[i - 1];
  seg_[0] = g;
  if (n_seg_ < kSegments) n_seg_++;
  ended_++;
  cur_state_ = state;
  cur_start_s_ = now_s;
}

void RestedBattery::add(uint64_t now_us, uint16_t mv, bool no_battery) {
  if (no_battery) {
    for (uint32_t i = 0; i < kMaxS; i++) max_[i] = 0;
    return;
  }
  if (mv == 0) return;
  uint32_t s = (uint32_t)(now_us / 1000000u);
  uint32_t k = s % kMaxS;
  if (sec_[k] != s) {  // a new second in this slot: the old one (kMaxS ago) leaves
    sec_[k] = s;
    max_[k] = 0;
  }
  if (mv > max_[k]) max_[k] = mv;
}

bool RestedBattery::mv(uint64_t now_us, uint16_t* out) const {
  uint32_t s = (uint32_t)(now_us / 1000000u);
  uint16_t best = 0;
  for (uint32_t i = 0; i < kMaxS; i++)
    if (max_[i] != 0 && s - sec_[i] < window_s_ && max_[i] > best) best = max_[i];
  if (best == 0) return false;
  *out = best;
  return true;
}

Battery::Battery(const ModelNumbers& n, const BatteryMarks& marks)
    : marks_(marks), rested_((uint32_t)n.loops.battery.rested_window_s) {
}

void Battery::step(const state::Reading& r, const BoardSaid& said) {
  const kilo_telemetry_t& t = r.t;
  const bool fresh = r.count != seen_;
  if (fresh) {
    seen_ = r.count;
    usb_ = (t.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY) != 0;
    rested_.add(r.at_us, t.batt_mv, usb_);
    if (!usb_ && t.batt_mv != 0) {
      readings_++;
      now_.reading_mv = t.batt_mv;
      if (min_mv_ == 0 || t.batt_mv < min_mv_) min_mv_ = t.batt_mv;
    }
  }
  now_.board_low = r.count > said.started_at && t.mode == KILO_MODE_LOW_BATT;
  now_.board_critical = said.critical;

  uint16_t mv = 0;
  bool has = !usb_ && rested_.mv(fresh ? r.at_us : said.at_us, &mv);
  now_.rested_mv = has ? mv : 0;
  now_.tired = power::tired(now_.tired, now_.board_low, has, mv, marks_);
  if (now_.board_critical || (has && mv <= marks_.empty_mv)) now_.level = KILO_PACK_LEVEL_EMPTY;
  else if (now_.tired) now_.level = KILO_PACK_LEVEL_TIRED;
  else if (usb_) now_.level = KILO_PACK_LEVEL_USB;
  else if (has) now_.level = KILO_PACK_LEVEL_OK;
  else now_.level = KILO_PACK_LEVEL_UNKNOWN;
}

void battery_now(const state::Body&, const state::Reading& reading, const BoardSaid& said, Battery* battery) {
  battery->step(reading, said);
}

kilo_rec_pack_stretch_t record(const BatteryTrend::Segment& s, bool asleep) {
  const bool told = s.slope_x10 != BatteryTrend::kNoTrend;
  const int32_t slope = !told ? 0 : s.slope_x10 > INT16_MAX ? INT16_MAX : s.slope_x10 < INT16_MIN ? INT16_MIN : s.slope_x10;
  return {asleep, s.end_s - s.start_s, s.first_mv, s.last_mv, told, (int16_t)slope};
}

kilo_rec_pack_state_t record(const PackNow& now) { return {now.level, now.tired, now.rested_mv}; }

bool differs(const kilo_rec_pack_state_t& a, const kilo_rec_pack_state_t& b) {
  return a.level != b.level || a.tired != b.tired || a.rested_mv != b.rested_mv;
}

bool Battery::rested_mv(uint16_t* mv) const {
  if (now_.rested_mv == 0) return false;
  *mv = now_.rested_mv;
  return true;
}

bool Battery::judge_mv(uint16_t* mv, bool* at_rest) const {
  *at_rest = rested_mv(mv);
  if (*at_rest) return true;
  *mv = now_.reading_mv;
  return now_.reading_mv != 0;
}

}  // namespace power
}  // namespace kilo
