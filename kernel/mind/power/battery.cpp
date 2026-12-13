#include "power/battery.h"
#include "proto/kilo_protocol.h"
#include "remote/keys.h"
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

uint16_t move_min_mv(const MoveTable& table, const char* move, uint16_t design, uint16_t* plays) {
  for (uint32_t i = 0; table.moves != nullptr && move != nullptr && i < table.n; i++) {
    if (str_eq(table.moves[i].name, move) && table.moves[i].design == design) {
      if (plays != nullptr) *plays = table.moves[i].plays;
      uint16_t lim = table.moves[i].limit_mv;
      return lim > KILO_BATTERY_EMPTY_MV ? lim : (uint16_t)KILO_BATTERY_EMPTY_MV;
    }
  }
  if (plays != nullptr) *plays = 0;
  return table.unrun_mv > KILO_BATTERY_EMPTY_MV ? table.unrun_mv : (uint16_t)KILO_BATTERY_EMPTY_MV;
}

uint16_t keys_need_mv(const MoveTable& table) {
  uint16_t need = KILO_BATTERY_EMPTY_MV;
  for (const remote::Key& k : remote::kKeyTable) {
    const char* move = remote::key_move(k);
    if (move == nullptr) continue;
    uint16_t m = move_min_mv(table, move, tricks::move_design(move));
    if (m > need) need = m;
  }
  return need;
}

bool tired(bool was, bool low_mode, bool has, uint16_t rested_mv, uint16_t need_mv) {
  if (low_mode) return true;
  if (!has) return false;
  return rested_mv < (was ? tired_clear_mv(need_mv) : tired_under_mv(need_mv));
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
  cur_state_ = state;
  cur_start_s_ = now_s;
}

void RestedBattery::add(uint64_t now_us, uint16_t mv, bool no_battery) {
  if (no_battery) {
    for (uint32_t i = 0; i < kWindowS; i++) max_[i] = 0;
    return;
  }
  if (mv == 0) return;
  uint32_t s = (uint32_t)(now_us / 1000000u);
  uint32_t k = s % kWindowS;
  if (sec_[k] != s) {  // a new second in this slot: the old one (kWindowS ago) leaves
    sec_[k] = s;
    max_[k] = 0;
  }
  if (mv > max_[k]) max_[k] = mv;
}

bool RestedBattery::mv(uint64_t now_us, uint16_t* out) const {
  uint32_t s = (uint32_t)(now_us / 1000000u);
  uint16_t best = 0;
  for (uint32_t i = 0; i < kWindowS; i++)
    if (max_[i] != 0 && s - sec_[i] < kWindowS && max_[i] > best) best = max_[i];
  if (best == 0) return false;
  *out = best;
  return true;
}

namespace {
const struct {
  uint16_t mv;
  double pct;
} kBatteryCurve[KILO_BATTERY_CURVE_LEN] = KILO_BATTERY_CURVE_INIT;
constexpr int kCurveN = KILO_BATTERY_CURVE_LEN;
}  // namespace

double battery_percent(uint16_t mv) {
  if (mv <= kBatteryCurve[0].mv) return kBatteryCurve[0].pct;
  if (mv >= kBatteryCurve[kCurveN - 1].mv) return kBatteryCurve[kCurveN - 1].pct;
  for (int i = 0; i + 1 < kCurveN; i++) {
    double v0 = kBatteryCurve[i].mv, v1 = kBatteryCurve[i + 1].mv;
    if (v0 <= mv && mv <= v1) {
      double p0 = kBatteryCurve[i].pct, p1 = kBatteryCurve[i + 1].pct;
      return p0 + (p1 - p0) * (mv - v0) / (v1 - v0);
    }
  }
  return 0.0;  // unreachable
}

BatteryMarks battery_marks(const MoveTable& table) {
  BatteryMarks m;
  m.empty_mv = KILO_BATTERY_EMPTY_MV;
  m.need_mv = keys_need_mv(table);
  m.tired_mv = (uint16_t)tired_under_mv(m.need_mv);
  m.clear_mv = (uint16_t)tired_clear_mv(m.need_mv);
  m.flash_min_mv = KILO_BATTERY_FLASH_MIN_MV;
  m.measure_min_mv = KILO_BATTERY_MEASURE_MIN_MV;
  return m;
}

Battery::Battery(const BatteryMarks& marks) : marks_(marks) {
  now_.level = KILO_PACK_LEVEL_UNKNOWN;
  now_.need_mv = marks_.need_mv;
  now_.tired_mv = marks_.tired_mv;
  now_.clear_mv = marks_.clear_mv;
}

bool Battery::on_telemetry(uint64_t now_us, const kilo_telemetry_t& t) {
  bool no_battery = (t.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY) != 0;
  usb_ = no_battery;
  rested_.add(now_us, t.batt_mv, no_battery);
  if (!no_battery && t.batt_mv != 0) {
    now_.reading_mv = t.batt_mv;
    now_.reading_ms = (uint32_t)(now_us / 1000u);
    if (min_mv_ == 0 || t.batt_mv < min_mv_) min_mv_ = t.batt_mv;
    trend_.add(now_us, t.batt_mv, trend_state_);
  }
  now_.board_low = t.mode == KILO_MODE_LOW_BATT ? 1 : 0;
  return judge(now_us);
}

bool Battery::on_event(uint64_t now_us, const kilo_event_t& e) {
  if (e.code == KILO_EVENT_LOW_BATTERY && e.arg >= KILO_BATTERY_LEVEL_CRITICAL) now_.board_critical = 1;
  return judge(now_us);
}

bool Battery::on_reboot(uint64_t now_us) {
  now_.board_low = 0;
  now_.board_critical = 0;
  return judge(now_us);
}

bool Battery::tick(uint64_t now_us) { return judge(now_us); }

void Battery::power_state(uint64_t now_us, uint8_t state) {
  trend_.state_changed(now_us, state);
  trend_state_ = state;
}

bool Battery::judge(uint64_t now_us) {
  uint16_t mv = 0;
  bool has = !usb_ && rested_.mv(now_us, &mv);
  now_.rested_mv = has ? mv : 0;
  now_.tired = power::tired(now_.tired != 0, now_.board_low != 0, has, mv, marks_.need_mv) ? 1 : 0;
  if (now_.board_critical || (has && mv <= marks_.empty_mv)) now_.level = KILO_PACK_LEVEL_EMPTY;
  else if (now_.tired) now_.level = KILO_PACK_LEVEL_TIRED;
  else if (usb_) now_.level = KILO_PACK_LEVEL_USB;
  else if (has) now_.level = KILO_PACK_LEVEL_OK;
  else now_.level = KILO_PACK_LEVEL_UNKNOWN;
  return changed();
}

bool Battery::changed() const {
  return now_.level != rec_.level || now_.tired != rec_.tired || now_.board_low != rec_.board_low ||
         now_.board_critical != rec_.board_critical || now_.rested_mv != rec_.rested_mv ||
         now_.need_mv != rec_.need_mv;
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
