#include "vision/light.h"
#include "camera/sensor.h"
#include "cross/checks.h"
#include "state/kilo.h"
#include "state/view.h"
#include "util/dmath.h"
#include "vision/follow.h"
#include "vision/match.h"
#include "vision/points.h"

namespace kilo {
namespace vision {
namespace {

constexpr int kEvery = 4;  // every fourth pixel of every fourth row

struct Numbers {
  double line_us, black, gain_most;
  uint32_t frame0;
  template <class N>
  explicit Numbers(const N& n)
      : line_us(n.model.camera.line_us), black(n.model.camera.black_level), gain_most(n.model.camera.gain_most), frame0(uint32_t(n.model.camera.frame_lines)) {}
};

double us_of(const camera::Exposure& e, const Numbers& n) { return e.lines_q4 / 16.0 * n.line_us; }
double light_of(const camera::Exposure& e, const Numbers& n) { return us_of(e, n) * e.gain_q4 / 16.0; }
double light_of(const camera::Setting& s, const Numbers& n) { return s.lines_q4 / 16.0 * n.line_us * s.gain_q4 / 16.0; }
bool same(const camera::Exposure& a, const camera::Exposure& b) {
  return a.lines_q4 == b.lines_q4 && a.gain_q4 == b.gain_q4 && a.frame_lines == b.frame_lines && a.by_hand == b.by_hand;
}
bool same(const camera::Setting& a, const camera::Setting& b) { return a.lines_q4 == b.lines_q4 && a.gain_q4 == b.gain_q4 && a.frame_lines == b.frame_lines; }

// How many times its own length the frame is: 1, 2, 4 ..
uint32_t times_of(const camera::Exposure& e, const Numbers& n) {
  uint32_t m = 1;
  while (e.frame_lines != 0 && uint32_t(e.frame_lines) * 2 > n.frame0 * m * 3) m *= 2;  // (past one and a half times m)
  return m;
}
double frame_most_us(uint32_t times, const Numbers& n) { return (times * n.frame0 - camera::sensor::kFrameSpare) * n.line_us; }

// The picture's levels on the grid, the part under his face left out; and against the picture before, when there is one.
void observe(const state::Body& body, const Working& p, const Working* before, Light* l) {
  const auto& set = body.numbers.loops.light;
  const View view(body.numbers.model.camera, p.width, p.height);
  uint32_t hist[256] = {};
  uint32_t n = 0, sum = 0;
  int64_t apart = 0, apart2 = 0;
  for (int y = kEvery / 2; y < p.height; y += kEvery)
    for (int x = kEvery / 2; x < p.width; x += kEvery) {
      if (!view.clear({x, y, x + 1, y + 1})) continue;
      const int v = p.px[y * p.width + x];
      hist[v]++, n++, sum += uint32_t(v);
      if (before != nullptr) {
        const int d = v - before->px[y * p.width + x];
        apart += d, apart2 += d * d;
      }
    }
  if (n == 0) return;
  l->any = true;
  l->level = uint8_t(sum / n);
  uint32_t under = 0, over = 0;
  for (int v = 255; v >= int(set.clipped_level); --v) over += hist[v];
  l->clipped = uint8_t(100 * over / n);
  const uint32_t dark_at = n / 100, bright_at = n - uint32_t(n * set.clip_pct / 100);
  bool dark_said = false;
  l->bright = 255;
  for (int v = 0; v < 256; ++v) {
    under += hist[v];
    if (!dark_said && under > dark_at) l->dark = uint8_t(v), dark_said = true;
    if (under >= bright_at) {
      l->bright = uint8_t(v);
      break;
    }
  }
  if (before == nullptr) return;
  // The noise: what is left of the difference when the light's own change (its mean) and what moved (more than three of its
  // deviations off) are taken out; half of it is each picture's. Much taken out: something moved, nothing is said.
  const double mean = double(apart) / n, var = double(apart2) / n - mean * mean, far = set.noise_out_sd * set.noise_out_sd * var + 1;
  double kept2 = 0;
  uint32_t kept = 0;
  for (int y = kEvery / 2; y < p.height; y += kEvery)
    for (int x = kEvery / 2; x < p.width; x += kEvery) {
      if (!view.clear({x, y, x + 1, y + 1})) continue;
      const double d = p.px[y * p.width + x] - before->px[y * p.width + x] - mean;
      if (d * d <= far) kept2 += d * d, kept++;
    }
  if (kept * 10 >= n * 9) l->noise_q4 = uint16_t(d_min(16 * d_sqrt(kept2 / kept / 2) + 0.5, 0xFFFE));
}

// How fast the picture moves between two moments, px of the working picture a second. False: the gyro and the head do not say.
bool moving(const state::Body& body, const cross::Samples& raw, const state::Sent& sent, double from_us, double to_us, double* px_s) {
  double way[3];
  if (!(to_us > from_us) || !cross::picture_turned(body, raw, sent, from_us, to_us, body.numbers.model.follow.hold_ms * 1000.0, way)) return false;
  *px_s = smeared_px(body, way) / ((to_us - from_us) / 1e6);
  return true;
}

// The fastest of the last pictures, as far back as `over_us`.
double held_px_s(const Light& l, uint64_t now_us, uint64_t over_us) {
  double most = 0;
  for (int i = 0; i < Light::kRates && i < l.rates; ++i)
    if (now_us - l.rate[i].t_us <= over_us) most = d_max(most, l.rate[i].px_s);
  return most;
}

double still_px_s(const state::Body& body) { return body.numbers.loops.still.level_dps * state::px_per_deg(body, kWorkingW); }

// The registers as they were read: another than the newest kept goes in front.
void keep(const camera::Exposure& registers, uint32_t after, Light* l) {
  if (registers.lines_q4 == 0 || (l->reads != 0 && same(l->read[0].registers, registers))) return;
  for (int i = Light::kKept - 1; i > 0; --i) l->read[i] = l->read[i - 1];
  l->read[0] = {after, registers};
  if (l->reads < Light::kKept) l->reads++;
}
camera::Exposure in_force(const Light& l, uint32_t seq, uint32_t lag) {
  for (int i = 0; i < l.reads; ++i)
    if (l.read[i].after + 1 + lag <= seq) return l.read[i].registers;
  return l.reads != 0 ? l.read[l.reads - 1].registers : camera::Exposure();
}

// A light (us of exposure times the gain) as a setting: the exposure first, up to most_us, then the gain.
camera::Setting split(double light, double most_us, uint32_t times, const Numbers& n) {
  camera::Setting s;
  double lines = d_clamp(d_round(d_min(light, most_us) / n.line_us), 1, d_max(1, d_round(most_us / n.line_us - 0.5)));
  const double gain = d_clamp(light / (lines * n.line_us), 1, n.gain_most);
  s.lines_q4 = uint32_t(lines) * 16u;
  s.gain_q4 = uint16_t(d_iround(gain * 16));
  s.frame_lines = uint16_t(times * n.frame0);
  return camera::sensor::taken(s);
}

// The exposure a turn allows. As long as there is light enough for it, the one that smears no further than points takes new
// corners from ([model.points] blur_px); with less light, as much longer as a picture of level_turn needs at the highest gain
// (turn_us), up to what follow still follows through ([model.follow] blur_px). On a ladder of steps down from the frame's
// longest, so it changes when the turn has changed by much, not with every picture.
double smear_most_us(const state::Body& body, double px_s, double turn_us, const Numbers& n) {
  double us = frame_most_us(1, n);
  const double sharp = px_s > 0 ? body.numbers.model.points.blur_px / px_s * 1e6 : us, soft = follow_us(body, px_s);
  const double bound = d_clamp(turn_us, sharp, d_max(sharp, soft)), step = d_max(body.numbers.loops.light.smear_step, 1.05);
  while (us > bound && us > n.line_us) us /= step;
  return us;
}

}  // namespace

void gathered_over(const state::Body& body, uint64_t t_us, const camera::Exposure& exposed, double* from_us, double* to_us) {
  *to_us = double(t_us) - state::row_after_ms(body, 1) * 1000 / 2;
  *from_us = *to_us - camera::gathered_us(exposed);
}

double noise_at(const state::Body& body, double gain, double level) {
  const auto& c = body.numbers.model.camera;
  const double read = c.noise_read * gain;
  // (and what rounding a pixel to a whole grey level adds: a twelfth, squared)
  return d_sqrt(read * read + c.noise_shot * gain * d_max(level - c.black_level, 0) + 1.0 / 12);
}

uint16_t line_ns(const state::Body& body) { return uint16_t(body.numbers.model.camera.line_us * 1000 + 0.5); }

uint32_t picture_us(const state::Body& body, const camera::Exposure& registers) {
  const Numbers n(body.numbers);
  return uint32_t((registers.frame_lines != 0 ? registers.frame_lines : n.frame0) * n.line_us + 0.5);
}

void light(const state::Body& body, const Working& picture, const Working& before, const cross::Samples& raw, const state::Sent& sent,
           const camera::Exposure& registers, Light* io) {
  Light& l = *io;
  const auto& set = body.numbers.loops.light;
  const Numbers n(body.numbers);
  const uint32_t was_seq = l.seq;
  const uint64_t was_us = l.t_us;
  l.any = l.expected = l.asked = l.turn_known = false;
  l.seq = picture.seq, l.t_us = picture.t_us;
  l.noise_q4 = 0xFFFF, l.lag = 0xFF, l.flags = 0;
  keep(registers, was_seq != 0 && was_seq < picture.seq ? was_seq : picture.seq - 1, &l);
  l.exposed = in_force(l, picture.seq, uint32_t(set.lag_pictures));
  if (picture.width != kWorkingW || picture.height != kWorkingH) return;

  // 1. how fast the picture moves: the fastest stretch since the picture before, and that held
  const double t = double(picture.t_us), step_us = set.rate_ms * 1000.0, ahead = body.numbers.model.follow.hold_ms * 1000.0;
  double from = was_us != 0 && t - double(was_us) < 1e6 ? double(was_us) : t - step_us, fastest = 0;
  for (; from < t; from += step_us) {
    double px_s;
    if (!moving(body, raw, sent, from, d_min(from + step_us, t) + (from + step_us >= t ? ahead : 0), &px_s)) continue;
    l.turn_known = true;
    fastest = d_max(fastest, px_s);
  }
  const double still_at = still_px_s(body);
  if (l.turn_known && fastest > still_at) l.moved_us = picture.t_us, l.moved = true;
  l.rate[l.rates++ % Light::kRates] = {picture.t_us, fastest};
  l.px_s = held_px_s(l, picture.t_us, uint64_t(set.still_ms) * 1000u);
  l.still = !l.moved || picture.t_us - l.moved_us >= uint64_t(set.still_ms) * 1000u;
  l.body_us = picture.t_us;

  // 2. observe
  const bool like_before = before.width == picture.width && before.height == picture.height && before.seq + 1 == picture.seq && l.was &&
                           l.was_seq == before.seq && l.still && fastest <= still_at && l.exposed.lines_q4 != 0 && same(l.exposed, l.was_exposed);
  observe(body, picture, like_before ? &before : nullptr, &l);
  if (!l.any) return;
  const double signal = l.level - n.black, gain = l.exposed.gain_q4 / 16.0;
  const bool known = l.exposed.lines_q4 != 0, clipped = l.clipped > set.clip_pct;
  const double noise_model = noise_at(body, known ? gain : 1, l.level);
  l.noise_model_q4 = uint16_t(d_min(16 * noise_model + 0.5, 0xFFFE));
  // (what points holds a corner against: the model's, by how the noise measured between still pictures has stood to it)
  if (l.noise_q4 != 0xFFFF) l.noise_by += set.noise_take * (d_clamp(l.noise_q4 / 16.0 / noise_model, 1 / set.noise_most, set.noise_most) - l.noise_by);
  l.noise_held_q4 = uint16_t(d_min(16 * noise_model * l.noise_by + 0.5, 0xFFFE));

  // 3. predict, and what is left
  if (l.was && l.was_seq + 1 == picture.seq && known && l.was_exposed.lines_q4 != 0 && !clipped && l.was_clipped <= set.clip_pct &&
      l.was_level > n.black + 2) {
    const double expected = d_min(n.black + (l.was_level - n.black) * light_of(l.exposed, n) / light_of(l.was_exposed, n), 255);
    l.expected = true;
    l.expected_level = uint8_t(expected + 0.5);
    l.off_q4 = int16_t(d_iround((l.level - expected) * 16));
  }
  // ... a step asked: whether it shows yet
  if (l.step.any && picture.seq > l.step.after) {
    const uint32_t since = picture.seq - l.step.after - 1;
    const double half = l.step.from * d_sqrt(l.step.step);
    if (!l.still || clipped) l.step.clean = false;  // (the view changed too: it says nothing of the sensor)
    if (l.step.step > 1 ? signal >= half : signal <= half) {
      if (l.step.clean) l.lag = uint8_t(since < 0xFE ? since : 0xFE), l.deaf = 0;
      l.step.any = false;
    } else if (since >= uint32_t(set.settle_pictures)) {
      if (l.step.clean) l.deaf = uint8_t(l.deaf < 255 ? l.deaf + 1 : 255);
      l.step.any = false;
    }
  }
  l.was = true, l.was_seq = picture.seq, l.was_level = l.level, l.was_clipped = l.clipped, l.was_exposed = l.exposed;

  // What a look's rate is made of: the exposure a picture of level_turn needs at the highest gain, in this light.
  if (known) {
    const double least = set.turn_least_ms * 1000.0, most = frame_most_us(1, n);
    l.turn_us = clipped ? 0 : signal < 1 ? most : light_of(l.exposed, n) * (set.level_turn - n.black) / signal / n.gain_most;
    l.needs_us = uint32_t(d_clamp(l.turn_us, least, most));
    l.may_dps = uint16_t(d_min(follow_dps(body, l.needs_us), 0xFFFF));
  }
  l.flags = uint8_t((l.still ? KILO_LIGHT_FLAGS_STILL : 0) | (l.turn_known ? KILO_LIGHT_FLAGS_TURN : 0) | (clipped ? KILO_LIGHT_FLAGS_CLIPPED : 0) |
                    (l.exposed.by_hand != 0 ? KILO_LIGHT_FLAGS_BY_HAND : 0));

  // 4. act
  if (registers.lines_q4 == 0) return;  // (the sensor does not say how it is set: nothing is asked of it)
  const double light_now = light_of(registers, n);
  const bool settled = known && same(l.exposed, registers) && !l.step.any;
  double want = light_now;
  uint8_t why = l.why;
  if (!settled) {
    l.flags |= KILO_LIGHT_FLAGS_WAITS;
  } else if (clipped) {
    want = light_now / d_sqrt(set.step_most), why = KILO_LIGHT_WHY_BRIGHT;
  } else if (signal < 1) {
    want = light_now * set.step_most, why = KILO_LIGHT_WHY_BLACK;
  } else {
    double ratio = (set.level_target - n.black) / signal;
    const double room = (set.bright_most - n.black) / d_max(l.bright - n.black, 1);
    why = KILO_LIGHT_WHY_LIGHT;
    if (room < ratio) ratio = room, why = KILO_LIGHT_WHY_BRIGHT;
    ratio = d_clamp(ratio, 1 / set.step_most, set.step_most);
    if (d_fabs(ratio - 1) * 100 >= set.dead_pct) want = light_now * ratio;
  }
  const double least_light = n.line_us;
  want = d_max(want, least_light);
  // ... the frame: longer only while still and much too dark for it
  const uint32_t now_times = times_of(registers, n);
  uint32_t times = 1;
  if (l.still) {
    const bool long_still = !l.moved || picture.t_us - l.moved_us >= uint64_t(set.slow_after_ms) * 1000u;
    times = now_times < 1 ? 1 : now_times > uint32_t(set.slow_most) ? uint32_t(set.slow_most) : now_times;
    while (long_still && times < uint32_t(set.slow_most) && want > frame_most_us(times, n) * n.gain_most * set.slow_from) times *= 2;
    while (times > 1 && want <= frame_most_us(times / 2, n) * n.gain_most) times /= 2;
  }
  const double smear_us = smear_most_us(body, l.px_s, l.turn_us, n), most_us = times > 1 ? frame_most_us(times, n) : smear_us;
  camera::Setting ask;
  const camera::Setting now = {registers.lines_q4, registers.gain_q4, registers.frame_lines};
  const bool too_long = us_of(registers, n) > most_us + n.line_us / 2;
  if (settled || too_long || times != now_times) {
    ask = split(want, most_us, times, n);
    if (too_long && smear_us < frame_most_us(1, n)) why = KILO_LIGHT_WHY_SMEAR;
    if (times > now_times) why = KILO_LIGHT_WHY_STILL;
    if (times < now_times && !l.still) why = KILO_LIGHT_WHY_MOVES;
  } else {
    ask = camera::sensor::taken(now);
  }
  if (ask.lines_q4 <= 16 && ask.gain_q4 <= camera::sensor::kGainLeast) l.flags |= KILO_LIGHT_FLAGS_LEAST;
  if (ask.gain_q4 >= uint32_t(n.gain_most * 16) && (ask.lines_q4 / 16 + 1) * n.line_us >= most_us) l.flags |= KILO_LIGHT_FLAGS_MOST;
  l.asked = !same(ask, l.ask);
  // (a step of the light large enough to be seen, asked of a picture that can show it: watched for)
  const double step = light_of(ask, n) / light_now;
  if (l.asked && !same(ask, now) && settled) {
    l.step.any = signal >= 1 && (step >= set.step_seen || step * set.step_seen <= 1);
    l.step.clean = l.still && !clipped && signal > 3 && n.black + signal * step < set.bright_most;
    l.step.after = picture.seq, l.step.step = step, l.step.from = signal;
  }
  l.ask = ask;
  if (l.asked) l.why = why;
}

bool light_moves(const state::Body& body, const cross::Samples& raw, const state::Sent& sent, const camera::Exposure& registers, uint64_t now_us,
                 Light* io) {
  Light& l = *io;
  const Numbers n(body.numbers);
  if (registers.lines_q4 == 0 || times_of(registers, n) <= 1 || raw.size() == 0) return false;
  const double to = d_min(double(now_us), double(raw.last().at_us)), from = to - body.numbers.loops.light.rate_ms * 1000.0;
  double px_s;
  if (from <= double(l.body_us) || !moving(body, raw, sent, from, to, &px_s)) return false;
  l.body_us = uint64_t(to);
  if (px_s <= still_px_s(body)) return false;
  l.moved_us = now_us, l.moved = true;
  l.rate[l.rates++ % Light::kRates] = {now_us, px_s};
  const camera::Setting ask = split(light_of(registers, n), smear_most_us(body, held_px_s(l, now_us, uint64_t(body.numbers.loops.light.still_ms) * 1000u), l.turn_us, n), 1, n);
  if (same(ask, l.ask)) return false;
  l.ask = ask, l.asked = true, l.why = KILO_LIGHT_WHY_MOVES;
  l.step.any = false;
  return true;
}

void record_of(const Light& l, kilo_rec_sight_light_t* out) {
  *out = {};
  out->seq = l.seq;
  out->lines = l.exposed.lines_q4, out->gain = l.exposed.gain_q4, out->frame_lines = l.exposed.frame_lines, out->line_ns = l.exposed.line_ns;
  out->level = l.level, out->dark = l.dark, out->bright = l.bright, out->clipped = l.clipped;
  out->noise = l.noise_q4;
  out->turn = uint16_t(d_min(l.px_s + 0.5, 0xFFFF));
  out->needs = uint16_t(d_min(l.needs_us / 16.0 + 0.5, 0xFFFF));
  out->may = l.may_dps;
  out->flags = l.flags;
}

void record_of(const Light& l, kilo_rec_light_expected_t* expected, kilo_rec_light_residual_t* residual) {
  *expected = {l.seq, l.expected_level, l.noise_model_q4};
  *residual = {l.seq, l.off_q4, int16_t(l.noise_q4 != 0xFFFF ? int(l.noise_q4) - int(l.noise_model_q4) : 32767), l.lag, l.deaf};
}

void record_of(const Light& l, kilo_rec_expose_t* out) { *out = {l.seq, l.ask.lines_q4, l.ask.gain_q4, l.ask.frame_lines, l.why}; }

}  // namespace vision
}  // namespace kilo
