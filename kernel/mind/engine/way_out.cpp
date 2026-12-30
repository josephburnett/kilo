#include "engine/way_out.h"
#include "engine/posture.h"

namespace kilo {
namespace engine {

namespace {
int8_t whole(int16_t a16) { return a16 == (int16_t)KILO_HEAD_NOT_HELD ? tricks::kAngleUnchanged : (int8_t)planner::round_i((real)a16 / 16); }

// Where he is `at` ticks into the way from a to b.
state::Moment on_the_way(const WayKey& a, const WayKey& b, int32_t at) {
  const real u = (real)(at - a.at) / (real)(b.at - a.at);
  return state::between(a.m, b.m, planner::round_i((b.eased ? tricks::eased(u) : u) * 1024));
}
}  // namespace

tricks::Trick WayOut::trick() const {
  tricks::Trick t = {};
  t.name = "way_out";
  t.legacy = "";
  t.n_frames = n;
  t.frames = frames;
  t.end_posture = end_posture;
  return t;
}

bool way_out(const tricks::Trick& t, uint8_t speed_q6, const Prediction& p, uint8_t frame, const state::Moment& from, uint32_t ticks,
             WayOut* out) {
  out->frame = frame;
  out->from = from;
  out->end_posture = t.end_posture;
  out->first = t.land_to != nullptr && frame < t.n_frames && p.n == t.n_frames && t.land_to[frame] < t.n_frames ? t.land_to[frame] : tricks::kNoLanding;
  out->n = 0;
  if (out->landing()) {
    out->speed_q6 = speed_q6;
    for (int f = out->first; f < t.n_frames; f++, out->n++) {
      out->at[out->n] = p.at[f];
      out->frames[out->n] = t.frames[f];
      for (int k = 0; k < kJoints; k++) out->frames[out->n].ang[k] = whole(p.at[f].joint[k]);  // (mirrored with it)
    }
    return true;
  }
  out->speed_q6 = tricks::kSpeedUnity;
  if (!posture_moment(t.end_posture, &out->at[0]) || !posture_frame(t.end_posture, (int)ticks, &out->frames[0])) return false;
  // (straight back his legs and tail go in the stop's time; his head is let go by the keys sent, which go by where he
  // is at each frame's end: a look in force has it, or it goes to the posture's own at the rate of his looks,
  // request/request.h head_rest, never in the legs' time. The frame, which the predictor follows, has the posture's.)
  out->at[0].joint[kPan] = out->at[0].joint[kTilt] = (int16_t)KILO_HEAD_NOT_HELD;
  out->n = 1;
  return true;
}

int way_keys(const WayOut& w, const int32_t* queued, int n_queued, WayKey out[kMostWayKeys]) {
  int n = 0, q = 0;
  out[n++] = {0, 0, false, w.from};
  const tricks::Trick t = w.trick();
  tricks::KeySeq seq(t, w.speed_q6);
  tricks::TrickKey k;
  WayKey a = out[0];  // the way's own key before: what a tick between two of them is worked out from
  while (w.n != 0 && seq.next(&k)) {
    const WayKey b = {(int32_t)k.at, k.frame, k.ease == tricks::kCosine, w.at[k.frame]};
    while (q < n_queued && queued[q] <= a.at) q++;
    // a key between two that ease: the board eases from key to key, so the way is sent as straight pieces of its curve
    const bool cut = q < n_queued && queued[q] < b.at;
    int32_t piece = a.at;
    for (int i = 1; cut && piece < b.at; ) {
      while (i < kPieces && a.at + (b.at - a.at) * i / kPieces <= piece) i++;
      int32_t next = b.eased ? a.at + (b.at - a.at) * i / kPieces : b.at;
      if (q < n_queued && queued[q] <= next) next = queued[q++];
      if (next >= b.at) break;
      out[n++] = {next, b.frame, false, on_the_way(a, b, next)};
      piece = next;
    }
    out[n++] = b;
    if (cut) out[n - 1].eased = false;
    a = b;
  }
  for (; q < n_queued; q++)  // after it: he stays there
    if (queued[q] > a.at) out[n++] = {queued[q], a.frame, false, a.m};
  return n;
}

}  // namespace engine
}  // namespace kilo
