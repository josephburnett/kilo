#include "falls.h"
#include "recording.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <map>
#include <memory>
#include "camera/camera.h"
#include "record/old_text.h"
#include "record/pictures.h"

using namespace kilo::recording;

namespace {


const Recording& rec(const void* r) { return *static_cast<const Recording*>(r); }

template <int N>
void say(char (&to)[N], const std::string& s) {
  snprintf(to, N, "%s", s.c_str());
}

uint8_t* given(const std::vector<uint8_t>& v, uint32_t* n) {
  uint8_t* p = (uint8_t*)malloc(v.size() + 1);
  memcpy(p, v.data(), v.size());
  *n = (uint32_t)v.size();
  return p;
}

int spans(const std::vector<Span>& v, kr_run* o, int cap) {
  for (int n = 0; n < (int)v.size() && n < cap; n++) o[n] = {0, 0, v[n].from_us, v[n].to_us};
  return (int)v.size();
}

}  // namespace

extern "C" {

void* kr_open(const uint8_t* data, uint64_t n, char* why, int cap) {
  Recording* r = new Recording();
  if (n < UINT32_MAX && r->open(data, (size_t)n)) return r;
  snprintf(why, (size_t)cap, "%s", r->why());
  delete r;
  return nullptr;
}

void* kr_open_log(const char* text, uint64_t n) {
  Recording* r = new Recording();
  r->open_log(text, (size_t)n);
  return r;
}

void kr_close(void* r) { delete static_cast<Recording*>(r); }

void kr_say(const void* h, kr_says_t* o) {
  const Recording& r = rec(h);
  *o = {};
  o->first_us = r.first_us();
  o->last_us = r.last_us();
  o->n_items = (int32_t)r.items().size();
  o->n_blocks = (int32_t)r.blocks().size();
  o->bad_records = r.bad_records();
  o->garbage = r.garbage();
  o->bytes = (uint32_t)r.bytes().size();
  o->blocks_at = (uint32_t)(r.blocks_bytes() - r.bytes().data());
  o->blocks_bytes = (uint32_t)r.blocks_size();
  o->meta_bytes = (int32_t)r.meta().size();
  o->typed = r.typed();
  o->bare = r.bare();
  o->start_us = -1;
  for (const auto& s : r.of<kilo_rec_start_t>(KILO_WALK_RECORD_START)) o->start_us = (int64_t)((uint64_t)s.v.clock_hi << 32 | s.v.clock_lo);
  o->body = r.body();
  o->senses = r.senses();
  o->checks = r.checks();
  o->settles = r.settles();
  o->lands = r.lands();
  o->feels = r.feels();
  o->restart_asked = !r.of<kilo_rec_restart_t>(KILO_WALK_RECORD_RESTART).empty();
}

const char* kr_meta(const void* r) { return rec(r).meta().c_str(); }
const uint8_t* kr_bytes(const void* r) { return rec(r).bytes().data(); }
const Item* kr_items(const void* r) { return rec(r).items().data(); }
const Block* kr_blocks(const void* r) { return rec(r).blocks().data(); }

int kr_size(int kind, int msg, int old) {
  const LayoutRow* l = layout_of((uint8_t)kind, (uint8_t)msg, old != 0);
  return l != nullptr ? l->size : -1;
}

int kr_rows(const void* h, int kind, int msg, int old, uint8_t* o, uint64_t cap) {
  const Recording& r = rec(h);
  const int size = kr_size(kind, msg, old);
  if (size < 0) return 0;
  int n = 0;
  uint64_t at = 0;
  for (const Item& i : r.items()) {
    if (i.kind != kind || i.msg != msg || !!(i.flags & Item::kOld) != (old != 0)) continue;
    n++;
    if (at + (uint64_t)size > cap) continue;
    const uint32_t have = i.len < (uint32_t)size ? i.len : (uint32_t)size;
    memcpy(o + at, r.payload(i), have);
    memset(o + at + have, 0, (size_t)size - have);
    at += (uint64_t)size;
  }
  return n;
}

int kr_texts(const void* h, int kind, int k, kr_span* o, int cap) {
  const Recording& r = rec(h);
  int n = 0;
  for (const Item& i : r.items()) {
    if (i.kind != kind) continue;
    const std::string_view t = r.text(i, k);
    if (n < cap) o[n] = {t.empty() ? 0 : (uint32_t)((const uint8_t*)t.data() - r.bytes().data()), (uint32_t)t.size()};
    n++;
  }
  return n;
}

int kr_stream(const void* h, const char* name, int64_t* t_us, double* v, int cap) {
  const Recording& r = rec(h);
  Column c;
  if (!find_column(name, &c)) return -1;
  int n = 0;
  for (const Item& i : r.items()) {
    if (i.kind != c.layout->kind || i.msg != c.layout->msg || (i.flags & Item::kOld)) continue;
    if (n < cap) t_us[n] = i.t_us, v[n] = value_of(r, i, c);
    n++;
  }
  return n;
}

int kr_mark(const char* text, int n, kr_span* o, int cap) {
  const MarkLine m = parse_mark(std::string_view(text, (size_t)n));
  int k = 0;
  auto put = [&](std::string_view s) {
    const bool inside = s.data() >= text && s.data() + s.size() <= text + n;
    if (k < cap) o[k] = {inside ? (uint32_t)(s.data() - text) : UINT32_MAX, (uint32_t)s.size()};
    k++;
  };
  put(m.word);
  for (const Pair& p : m.fields) put(p.key), put(p.value);
  return k;
}

int kr_runs(const void* h, int64_t lo, int64_t hi, kr_run* o, int cap) {
  int n = 0;
  for (const Run& x : runs(rec(h), lo, hi)) {
    if (n < cap) o[n] = {x.id, x.kind, x.begin_us, x.end_us};
    n++;
  }
  return n;
}

void kr_span_of(const void* h, const kr_run* run, kr_run* o) {
  const Span s = span_of(rec(h), {run->id, (uint8_t)run->kind, run->begin_us, run->end_us});
  *o = {run->id, run->kind, s.from_us, s.to_us};
}

double kr_turned(const void* h, uint32_t walk, int* offset_known) {
  Turn t;
  for (const Run& x : runs(rec(h)))
    if (x.id == walk) t = turn_of(rec(h), x);
  *offset_known = t.offset_known;
  return t.deg;
}

int kr_body_moves(const void* h, kr_body_move* o, int cap) {
  int n = 0;
  for (const BodyMove& m : body_moves(rec(h))) {
    if (n < cap)
      o[n] = {m.t_us, m.until_us, m.posture, m.transition_ticks, -m.from[1] / 16.0, m.from[0] / 16.0, -m.to[1] / 16.0, m.to[0] / 16.0};
    n++;
  }
  return n;
}

int kr_is_old_frame(int msg, int len) { return is_old_frame((uint8_t)msg, (uint32_t)len); }

double kr_joint_travel(int arg, int* joint) {
  const JointTravel t = joint_travel((int16_t)arg);
  *joint = t.joint;
  return t.cut_deg;
}

int64_t kr_start_by_log(const void* r, const void* log) { return start_by_log(rec(r), rec(log)); }


int kr_sleeps(const void* h, int64_t lo, int64_t hi, kr_run* o, int cap) { return spans(sleeps(rec(h), lo, hi), o, cap); }
int kr_maintenance(const void* h, int64_t lo, int64_t hi, kr_run* o, int cap) { return spans(maintenance(rec(h), lo, hi), o, cap); }

int kr_plays(const void* h, int64_t lo, int64_t hi, kr_play* o, int cap) {
  int n = 0;
  std::unique_ptr<Falls> falls;
  for (const Play& p : plays(rec(h), lo, hi)) {
    if (n++ >= cap) continue;
    if (falls == nullptr) falls = std::make_unique<Falls>(rec(h));
    kr_play& x = o[n - 1];
    x = {};
    say(x.trick, p.trick);
    x.run = p.run;
    x.made = p.made;
    x.begin_us = p.begin_us, x.play_us = p.play_us, x.end_us = p.end_us;
    x.stop_us = p.stop_us, x.watch_stop_us = p.watch_stop_us;
    x.fell_us = p.play_us == kNoTime ? kNoTime : falls->in(p.play_us, p.end_us);
    if (x.fell_us == kNoTime && p.reason == "FELL") x.fell_us = p.end_us;  // (the mind's word, the board's not here)
    x.base_tick = p.base_tick;
    say(x.reason, p.reason);
    say(x.why, p.why);
    x.speed = p.speed, x.mirror = p.mirror, x.design = p.design, x.by = p.by;
    say(x.mode, p.mode);
    x.battery_mv = p.battery_mv, x.end_battery_mv = p.end_battery_mv;
    x.elapsed_ms = p.elapsed_ms, x.expected_ticks = p.expected_ticks;
    x.stop_cause = p.stop_cause;
    say(x.stop_why, p.stop_why);
    x.landing = p.landing, x.land_from = p.land_from, x.land_to = p.land_to;
    const auto& v = p.verdict;
    x.has_verdict = p.has_verdict;
    x.off_balance = v.off_balance, x.refused = v.refused, x.reached = v.reached;
    x.has_worst = v.has_worst, x.worst_found = v.found;
    x.worst_deg = abs(v.worst) / 16.0, x.worst_at_ms = (int32_t)v.worst_at_ms, x.worst_frame = v.worst_frame;
    x.roll = v.measured[0] / 16.0, x.model_roll = v.model[0] / 16.0;
    x.nose_up = -v.measured[1] / 16.0, x.model_nose_up = -v.model[1] / 16.0;
    x.predicted = v.loaded, x.load_kgcm = v.load / 100.0, x.over_s = v.over / 100.0;
    x.adapted = v.adapted, x.load_joint = v.load_joint, x.load_frame = v.load_frame;
    x.margin_mm = v.margin / 10.0;
    x.refused_by = v.refused_by;
    x.limit = v.limit, x.limit_group = v.limit_group, x.limit_held = v.limit_held, x.limit_gave = v.limit_gave;
    x.limit_kgcm = v.limit_level / 100.0, x.limit_s = v.limit_asks / 100.0;
  }
  return n;
}

int kr_watch(const void* h, int64_t lo, int64_t hi, kr_watched* o, int cap) {
  int n = 0;
  for (const Watched& w : watched(rec(h), lo, hi)) {
    if (n++ >= cap) continue;
    kr_watched& x = o[n - 1];
    x = {};
    x.t_us = w.t_us, x.move = w.move, x.tick = w.tick, x.at_ms = (int32_t)w.at_ms, x.frame = w.frame, x.support = w.support;
    for (int a = 0; a < 2; a++) {
      x.expected[a] = w.expected[a] / 16.0, x.off[a] = w.off[a] / 16.0, x.ahead[a] = w.ahead[a] / 16.0, x.room[a] = w.room[a] / 16.0;
      x.rate[a] = w.rate[a] / 16.0, x.grown[a] = w.grown[a] / 16.0, x.predicted[a] = w.predicted[a], x.takes[a] = w.takes[a];
    }
    x.losing = w.losing, x.watched = w.watched, x.past = w.past, x.over = w.over, x.action = w.action, x.rule = w.rule, x.axis = w.axis;
  }
  return n;
}

int kr_tally(const kr_watched* w, int n, kr_tally_t* o, kr_tally_frame* frames, int cap) {
  *o = {};
  o->top = o->stop = -1;
  std::map<int32_t, kr_tally_frame> by;
  double square[2] = {}, farthest = -1;
  for (int i = 0; i < n; i++) {
    const kr_watched& x = w[i];
    const double off[2] = {x.off[0], -x.off[1]};
    for (int a = 0; a < 2; a++) {
      o->mean[a] += off[a], square[a] += off[a] * off[a];
      if (i == 0 || fabs(off[a]) > fabs(o->worst[a])) o->worst[a] = off[a], o->worst_us[a] = x.t_us;
    }
    const double far = std::max(fabs(off[0]), fabs(off[1]));
    if (x.watched && far > farthest) farthest = far, o->top = i;
    if (o->stop >= 0) continue;
    kr_tally_frame& f = by[x.frame];
    f.frame = x.frame, f.readings++;
    for (int a = 0; a < 2; a++) f.mean[a] += off[a];
    if (x.action != KILO_WATCH_ACTION_STOP) continue;
    o->stop = i;
  }
  o->readings = n;
  for (int a = 0; a < 2 && n > 0; a++) {
    o->mean[a] /= n, o->rms[a] = sqrt(square[a] / n);
    o->rms_less_mean[a] = sqrt(std::max(0.0, square[a] / n - o->mean[a] * o->mean[a]));
  }
  int k = 0;
  for (auto& [frame, f] : by) {
    for (double& m : f.mean) m /= f.readings;
    if (k++ < cap) frames[k - 1] = f;
  }
  return k;
}

int kr_file_kind(const uint8_t* data, uint64_t n) {
  const std::string_view kind = kind_of_file(data, n);
  return kind == ".krec" ? 1 : kind == ".kwalk" ? 2 : 0;
}

uint8_t* kr_as_file(const char* meta, uint32_t n_meta, const uint8_t* data, uint64_t n, uint64_t* n_out) {
  const std::vector<uint8_t> file = as_file({meta, n_meta}, data, n);
  if (file.empty()) return nullptr;
  uint8_t* out = (uint8_t*)malloc(file.size());
  memcpy(out, file.data(), file.size());
  *n_out = file.size();
  return out;
}

uint8_t* kr_without_pictures(const uint8_t* blocks, uint32_t n, kr_put_fn put, uint32_t* n_out) {
  return given(without_pictures(blocks, n, {put, nullptr}), n_out);
}

uint8_t* kr_with_pictures(const uint8_t* kept, uint32_t n, kr_get_fn get, uint32_t* n_out) {
  std::vector<uint8_t> out;
  return with_pictures(kept, n, {nullptr, get}, &out) ? given(out, n_out) : nullptr;
}

void kr_free(uint8_t* p) { free(p); }

void kr_unpack(const uint8_t* packed, uint32_t n, uint16_t* px) { kilo::camera::unpack(packed, n, px); }


}  // extern "C"
