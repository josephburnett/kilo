#include "recording.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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
  o->restart_asked = restart_asked(r);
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

int kr_is_old_frame(int msg, int len) { return is_old_frame((uint8_t)msg, (uint32_t)len); }

double kr_joint_travel(int arg, int* joint) {
  const JointTravel t = joint_travel((int16_t)arg);
  *joint = t.joint;
  return t.cut_deg;
}

int64_t kr_start_by_log(const void* r, const void* log) { return start_by_log(rec(r), rec(log)); }

int kr_guard_sagged(const char* why) { return guard_sagged(why); }

int kr_sleeps(const void* h, int64_t lo, int64_t hi, kr_run* o, int cap) {
  int n = 0;
  auto put = [&](int64_t from, int64_t to) {
    if (n < cap) o[n] = {0, 0, from, to};
    n++;
  };
  int64_t since = kNoTime;
  bool asleep = false;
  for (const SleepChange& c : sleeps(rec(h), lo, hi)) {
    if (!c.asleep) put(since, c.t_us), since = kNoTime;
    else if (asleep) put(since, kNoTime);
    if (c.asleep) since = c.t_us;
    asleep = c.asleep;
  }
  if (asleep) put(since, kNoTime);
  return n;
}

int kr_plays(const void* h, int64_t lo, int64_t hi, kr_play* o, int cap) {
  int n = 0;
  for (const Play& p : plays(rec(h), lo, hi)) {
    if (n++ >= cap) continue;
    kr_play& x = o[n - 1];
    x = {};
    say(x.trick, p.trick);
    x.run = p.run;
    x.made = p.made;
    x.begin_us = p.begin_us, x.play_us = p.play_us, x.end_us = p.end_us;
    x.stop_us = p.stop_us, x.watch_stop_us = p.watch_stop_us;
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
    x.off_balance = v.off_balance, x.refused = v.refused, x.reached = v.reached == 0xFF ? -1 : v.reached;
    x.has_worst = v.has_worst;
    x.worst_deg = v.worst / 16.0, x.worst_at_ms = (int32_t)v.worst_at_ms, x.worst_frame = v.worst_frame;
    x.roll = v.roll / 16.0, x.model_roll = v.model_roll / 16.0;
    x.nose_up = v.nose_up / 16.0, x.model_nose_up = v.model_nose_up / 16.0;
    x.predicted = v.predicted, x.load_kgcm = v.load / 100.0, x.over_s = v.over / 100.0, x.overload = v.overload;
    x.adapted = v.adapted, x.load_joint = v.load_joint, x.load_frame = v.load_frame == 0xFF ? -1 : v.load_frame;
    x.margin_mm = v.margin / 10.0;
    x.refused_by = p.refused_by;
  }
  return n;
}

int kr_watch(const void* h, int64_t lo, int64_t hi, kr_watched* o, int cap) {
  int n = 0;
  for (const Watched& w : watched(rec(h), lo, hi)) {
    if (n++ >= cap) continue;
    kr_watched& x = o[n - 1];
    x = {};
    x.t_us = w.t_us, x.tick = w.tick, x.at_ms = (int32_t)w.at_ms, x.frame = w.frame;
    for (int a = 0; a < 2; a++)
      x.expected[a] = w.expected[a] / 16.0, x.ahead[a] = w.ahead[a] / 16.0, x.room[a] = w.room[a] / 16.0, x.takes[a] = w.takes[a];
    x.watched = w.watched, x.past = w.past, x.over = w.over, x.action = w.action, x.rule = w.rule, x.axis = w.axis;
  }
  return n;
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
