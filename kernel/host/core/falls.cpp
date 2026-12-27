#include "falls.h"
#include <algorithm>
#include <memory>
#include "replay.h"

namespace kilo {
namespace recording {

namespace {
constexpr int64_t kSettledUs = KILO_LOOP_CARD_SETTLED_MS * 1000ll;

std::vector<Moment> account(const Recording& r) {
  std::vector<Moment> out;
  for (const auto& p : r.of<kilo_now_posture_t>(KILO_WALK_RECORD_POSTURE))
    out.push_back({p.t_us, (intent::State)p.v.state, p.v.down != 0});
  if (out.empty())
    for (const auto& s : r.of<kilo_rec_state_t>(KILO_WALK_RECORD_STATE))
      out.push_back({s.t_us, (intent::State)s.v.state, intent::fallen((intent::State)s.v.state)});
  if (!out.empty()) return out;
  auto over = std::make_unique<Replay>();
  const auto ran = [&]() {
    const state::Sensed& s = over->sensed();
    const Moment now = {(int64_t)over->reading().at_us, s.is(), s.down()};
    if (out.empty() || out.back().state != now.state || out.back().down != now.down) out.push_back(now);
  };
  for (const Item& i : r.items()) {
    const bool frame = i.kind == KILO_WALK_RECORD_RX || i.kind == KILO_WALK_RECORD_TX;
    if (i.kind != KILO_WALK_RECORD_PRIOR && !frame) continue;
    if (frame && (i.flags != 0 || i.t_us < 0)) continue;  // (a frame's type and number are before its payload)
    if (over->feed(i.kind, (uint64_t)i.t_us, r.payload(i) - (frame ? 2 : 0), i.len + (frame ? 2 : 0))) ran();
  }
  if (over->finish()) ran();
  return out;
}
}  // namespace

Falls::Falls(const Recording& r) : moments_(account(r)) {
  for (const Play& p : plays(r))
    if (p.play_us != kNoTime) begins_.push_back(p.play_us);
  for (const Run& w : runs(r))
    if (w.kind == KILO_RUN_KIND_WALK && w.begin_us != kNoTime) begins_.push_back(w.begin_us);
  for (const BodyMove& b : body_moves(r)) begins_.push_back(b.t_us);
  std::sort(begins_.begin(), begins_.end());
  for (const auto& e : r.of<kilo_event_t>(KILO_WALK_RECORD_RX, KILO_MSG_EVENT))
    if (e.v.code == KILO_EVENT_FELL) fells_.push_back(e.t_us);
}

int64_t Falls::until(int64_t begin_us, int64_t end_us) const {
  const auto next = std::upper_bound(begins_.begin(), begins_.end(), begin_us);
  const int64_t last = next == begins_.end() ? INT64_MAX : *next - 1;
  if (end_us == kNoTime) return last;
  for (size_t i = 0; i < moments_.size(); i++) {
    if (!moments_[i].upright()) continue;
    size_t k = i;  // upright from here to there
    while (k + 1 < moments_.size() && moments_[k + 1].upright()) k++;
    const int64_t settled = std::max(end_us, moments_[i].t_us) + kSettledUs;
    if (k + 1 == moments_.size() || moments_[k + 1].t_us >= settled) return std::min(last, settled);
    i = k;
  }
  return last;
}

int64_t Falls::in(int64_t begin_us, int64_t end_us) const {
  const int64_t till = until(begin_us, end_us);
  for (const int64_t t : fells_)
    if (t >= begin_us && t <= till) return t;
  return kNoTime;
}

}  // namespace recording
}  // namespace kilo
