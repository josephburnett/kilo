#include "record/old_text.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <algorithm>
#include <map>
#include "proto/kilo_names.h"
#include "watch/stages.h"

namespace kilo {
namespace recording {
namespace {

using std::string;
using std::string_view;
constexpr size_t kNone = string_view::npos;

bool starts(string_view s, string_view with) { return s.substr(0, with.size()) == with; }
bool has(string_view s, string_view what) { return s.find(what) != kNone; }
// s without `with` at its start; false and s as it was when it does not start so.
bool take(string_view* s, string_view with) {
  if (!starts(*s, with)) return false;
  s->remove_prefix(with.size());
  return true;
}
// The digits at s's start.
bool take(string_view* s, uint32_t* n) {
  size_t k = 0;
  uint32_t v = 0;
  while (k < s->size() && (*s)[k] >= '0' && (*s)[k] <= '9') v = v * 10 + (uint32_t)((*s)[k++] - '0');
  if (k == 0) return false;
  *n = v;
  s->remove_prefix(k);
  return true;
}
// s up to `until` (past it afterwards).
bool take_to(string_view* s, string_view until, string_view* out) {
  const size_t k = s->find(until);
  if (k == kNone) return false;
  *out = s->substr(0, k);
  s->remove_prefix(k + until.size());
  return true;
}
string lower(string_view s) {
  string o(s);
  for (char& c : o) c = (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
  return o;
}
int32_t whole(string_view s, int32_t none) {
  uint32_t v;
  string_view t = s;
  return take(&t, &v) && t.empty() ? (int32_t)v : none;
}
int32_t number(string_view s, int32_t none) {
  const string t(s);
  char* e;
  const long v = strtol(t.c_str(), &e, 10);
  return e != t.c_str() && *e == 0 ? (int32_t)v : none;
}
int16_t a16(double deg) { return (int16_t)lround(deg * 16); }
// The value of an enum by its name (proto/kilo_names.h), in any case.
uint8_t named(const char* (*name)(unsigned), string_view s, uint8_t none) {
  const string t(s);
  for (unsigned v = 0; v < 64; v++)
    if (strcasecmp(name(v), t.c_str()) == 0) return (uint8_t)v;
  return none;
}

struct Line {
  int64_t t_us;
  string text;
};
std::vector<Line> lines(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<Line> out;
  for (const Item& i : r.items())
    if (i.kind == KILO_WALK_RECORD_LOG && i.t_us >= lo && i.t_us <= hi) out.push_back({i.t_us, string(r.chars(i, 1))});
  return out;
}
struct Mark {
  int64_t t_us;
  MarkLine m;
};
std::vector<Mark> marks(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<Mark> out;
  for (const Item& i : r.items())
    if (i.kind == KILO_WALK_RECORD_MARK && i.t_us >= lo && i.t_us <= hi) out.push_back({i.t_us, parse_mark(r.chars(i))});
  return out;
}

// ---- the plays -------------------------------------------------------------------------------------------

constexpr int64_t kNearUs = 50000;  // an older recorder wrote a run's trick MARK just after the player's line
constexpr int64_t kEndMarkUs = 1000;

Verdict verdict_of(const MarkLine& m) {
  auto num = [&](string_view key, int32_t none = 0) { return number(m.get(key), none); };
  auto tenths = [&](string_view key) { return a16(num(key) / 10.0); };
  Verdict v;
  v.off_balance = m.get("off_balance") == "1";
  v.refused = m.get("refused") == "1";
  v.reached = (int16_t)num("reached", -1);
  if (m.has("worst")) {
    v.has_worst = v.found = true;
    v.worst = tenths("worst");
    v.worst_at_ms = (uint32_t)num("at_ms");
    v.worst_frame = (uint8_t)num("frame");
    v.measured[0] = tenths("roll"), v.model[0] = tenths("model_roll");
    v.measured[1] = (int16_t)-tenths("nose_up"), v.model[1] = (int16_t)-tenths("model_nose_up");
    v.worst_axis = abs(watch::wrap_a16(v.measured[0] - v.model[0])) >= abs(watch::wrap_a16(v.measured[1] - v.model[1])) ? 0 : 1;
  }
  if (m.has("load")) {
    v.loaded = true;
    v.load = (uint16_t)num("load");
    v.over = (uint16_t)num("over");
    v.adapted = (uint8_t)num("adapted");
    v.load_joint = (int8_t)num("joint", -1);
    v.load_frame = (int16_t)num("load_frame", -1);
    v.margin = (int16_t)num("margin", INT16_MIN);
  }
  return v;
}

// "trick NAME: rest": the trick player's line.
bool trick_line(string_view t, string_view* name, string_view* rest) {
  if (!take(&t, "trick ") || !take_to(&t, ": ", name) || has(*name, " ")) return false;
  *rest = t;
  return true;
}

// The plays in the player's log lines, joined to the runs already in out (their MARKs').
void plays_in_lines(const std::vector<Line>& in, std::vector<Play>* out) {
  size_t cur = kNone;
  std::vector<bool> ended(out->size(), false);
  for (const Line& g : in) {
    string_view name, rest;
    if (!trick_line(g.text, &name, &rest)) continue;
    string_view s = rest;
    uint32_t id, speed, design, tick;
    if (take(&s, "playing (id ") && take(&s, &id) && take(&s, ", speed ") && take(&s, &speed) && take(&s, "/64")) {
      const bool mirror = take(&s, ", mirrored");
      const bool designed = take(&s, ", design ") && take(&s, &design);
      const bool from = take(&s, "), from body tick ") && take(&s, &tick);
      cur = kNone;
      for (size_t k = 0; k < out->size() && cur == kNone; k++) {
        const Play& p = (*out)[k];
        if (p.run != 0 && p.trick == name && p.begin_us - kNearUs <= g.t_us && (p.end_us == kNoTime || g.t_us <= p.end_us))
          cur = k;
      }
      if (cur == kNone) {
        Play p;
        p.trick = name;
        p.made = true;
        p.begin_us = p.play_us = g.t_us;
        p.speed = (int32_t)speed;
        p.mirror = mirror;
        p.design = designed ? (int32_t)design : -1;
        cur = out->size();
        out->push_back(p);
        ended.push_back(false);
      } else if ((*out)[cur].play_us == kNoTime) {
        (*out)[cur].play_us = g.t_us;
      }
      (*out)[cur].base_tick = from ? (int32_t)tick : -1;
      continue;
    }
    if (cur == kNone || (*out)[cur].trick != name) continue;
    Play& p = (*out)[cur];
    constexpr string_view kStopping = ": stopping";
    if (p.stop_why.empty() && rest.size() > kStopping.size() && rest.substr(rest.size() - kStopping.size()) == kStopping) {
      p.stop_why = rest.substr(0, rest.size() - kStopping.size());
      p.stop_cause = KILO_STOP_CAUSE_WATCH;
      p.watch_stop_us = g.t_us;
      if (p.run == 0 && p.stop_us == kNoTime) p.stop_us = g.t_us;
      continue;
    }
    if (starts(rest, "landing: from ") && has(rest, " the planned way down")) {
      p.landing = 1;  // (the frames' names only)
      continue;
    }
    if (ended[cur]) continue;  // the player's own words for how it ended (an older run's end MARK could differ)
    const int64_t end = p.end_us != kNoTime && p.run != 0 ? p.end_us : g.t_us;
    s = rest;
    take(&s, "TRICK_DONE ");
    string_view said;
    uint32_t ms;
    string_view after = s;
    if (take_to(&after, " after ", &said) && !has(said, " ") && take(&after, &ms) && take(&after, " ms") &&
        (s.size() != rest.size() || said == "DONE" || said == "STOPPED" || said == "PREEMPTED" || said == "FELL")) {
      ended[cur] = true;
      if (p.reason != "?" && p.reason != said) {  // the MARK disagreed: the player's words
        p.elapsed_ms = p.expected_ticks = -1;
        p.why.clear();
      }
      p.reason = said;
      p.end_us = end;
      if (p.elapsed_ms < 0) p.elapsed_ms = (int32_t)ms;
      uint32_t ticks;
      if (p.expected_ticks < 0 && take(&after, " (expected ") && take(&after, &ticks)) p.expected_ticks = (int32_t)ticks;
    } else if (starts(rest, "refused: ") || starts(rest, "no link") || starts(rest, "the body ") || starts(rest, "POSE ")) {
      ended[cur] = true;
      p.reason = starts(rest, "refused") ? "REFUSED" : "FAILED";
      p.end_us = end;
      if (p.why.empty()) p.why = rest;
    }
  }
  for (Play& p : *out)
    if (p.stop_us != kNoTime && p.stop_cause < 0) p.stop_cause = KILO_STOP_CAUSE_ASKED;
}

void by_begin(std::vector<Play>* out) {
  std::stable_sort(out->begin(), out->end(), [](const Play& a, const Play& b) { return a.begin_us < b.begin_us; });
}

// What the verdict of an older play lacks and its lines and MARKs say: the frame its load was in, and the
// frame it had reached (the one its landing left, by the names in its path MARK).
void fill_frames(const std::vector<Line>& in, const std::vector<Mark>& ms, std::vector<Play>* out) {
  for (Play& p : *out) {
    if (p.play_us == kNoTime || (p.has_verdict && p.verdict.reached >= 0 && p.verdict.load_frame >= 0)) continue;
    const int64_t end = p.end_us != kNoTime ? p.end_us : INT64_MAX;
    string_view names;
    for (const Mark& m : ms)
      if (names.empty() && m.t_us >= p.begin_us && m.t_us <= end && m.m.word == "path") names = m.m.get("names");
    bool load = p.verdict.load_frame >= 0, landed = p.verdict.reached >= 0;
    for (const Line& g : in) {
      if (g.t_us < p.begin_us || g.t_us > end) continue;
      string_view s = g.text, frame, skip;
      uint32_t n;
      if (!load && take_to(&s, "servo load: ", &skip) && take_to(&s, ", frame ", &skip) && take(&s, &n) && starts(s, ")"))
        p.verdict.load_frame = (int16_t)n, load = true;
      s = g.text;
      if (landed || !take_to(&s, "landing: from ", &skip) || !take_to(&s, " the planned way down", &frame)) continue;
      landed = true;
      uint8_t at = 0;
      for (string_view rest = names, name; !rest.empty(); at++) {
        if (!take_to(&rest, ",", &name)) name = rest, rest = {};
        if (name == frame) {
          p.verdict.reached = at;
          break;
        }
      }
    }
  }
}

}  // namespace

std::vector<PathFrame> paths(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<PathFrame> out;
  double own_band = 0, band = 0;
  const auto each = [&](const Mark& m, string_view key, auto put) {
    string_view s = m.m.get(key), one;
    for (size_t k = 0; !s.empty(); k++) {
      if (!take_to(&s, ",", &one)) one = s, s = {};
      while (out.size() <= k) {
        PathFrame f{};
        f.t_us = m.t_us, f.frame = (int32_t)out.size();
        out.push_back(f);
      }
      put(&out[k], number(one, 0) / 10.0);
    }
  };
  for (const Mark& m : marks(r, lo, hi)) {
    if (m.m.word == "path") {
      each(m, "predicted", [](PathFrame* f, double v) { f->own = 1, f->nose_up = v; });
      each(m, "roll", [](PathFrame* f, double v) { f->own_roll = v; });
      if (m.m.has("band")) own_band = number(m.m.get("band"), 0) / 10.0;
    } else if (m.m.word == "model" && !m.m.has("l1_mm") && !m.m.has("com_x")) {
      each(m, "pitch", [](PathFrame* f, double v) { f->modelled = 1, f->pitch = v; });
      each(m, "roll", [](PathFrame* f, double v) { f->roll = v; });
      each(m, "wide", [](PathFrame* f, double v) { f->wide = v; });
      if (m.m.has("band")) band = number(m.m.get("band"), 0) / 10.0;
      string_view s = m.m.get("knot"), one;
      while (!s.empty()) {
        if (!take_to(&s, ",", &one)) one = s, s = {};
        int f, u, p, q;
        if (sscanf(string(one).c_str(), "%d:%d:%d:%d", &f, &u, &p, &q) != 4 || f < 0 || (size_t)f >= out.size()) continue;
        out[(size_t)f].bent = 1, out[(size_t)f].knot_u = u / 1000.0, out[(size_t)f].knot_pitch = p / 10.0, out[(size_t)f].knot_roll = q / 10.0;
      }
      for (PathFrame& f : out) f.modelled |= m.m.has("knot") ? 2 : 0;  // (2: it says which moves bend)
    }
  }
  for (PathFrame& f : out) f.own_band = own_band, f.band = band;
  return out;
}

bool old_get_up(string_view trick) { return has(trick, "righting"); }

int guard_sagged(string_view why) {
  if (has(why, "short of")) return 1;
  size_t at = why.find("off the path in ");
  if (at == kNone) return -1;
  const string s(why.substr(at));
  const char* colon = strstr(s.c_str(), ": ");
  if (colon == nullptr) return -1;
  float nose, model;
  if (sscanf(colon, ": nose up %f deg, the model %f", &nose, &model) != 2 &&
      sscanf(colon, ": nose up %f, the model %f", &nose, &model) != 2 &&
      sscanf(colon, ": %f deg, the model %f", &nose, &model) != 2 && sscanf(colon, ": %f, the model %f", &nose, &model) != 2)
    return -1;
  return nose < model;
}

int64_t start_by_log(const Recording& r, const Recording& log) {
  struct Seen {
    int in_record = 0, in_log = 0;
    int64_t later = 0;
  };
  std::map<string, Seen> seen;
  for (const Line& g : lines(r, INT64_MIN, INT64_MAX)) seen[g.text].in_record++, seen[g.text].later += g.t_us;
  for (const Line& g : lines(log, INT64_MIN, INT64_MAX)) seen[g.text].in_log++, seen[g.text].later -= g.t_us;
  std::vector<int64_t> later;
  for (const auto& s : seen)
    if (s.second.in_record == 1 && s.second.in_log == 1) later.push_back(s.second.later);
  if (later.empty()) return -1;
  std::nth_element(later.begin(), later.begin() + (long)later.size() / 2, later.end());
  return later[later.size() / 2];
}

std::vector<Play> plays_from_text(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<Play> out;
  const std::vector<Mark> ms = marks(r, lo, hi);
  const std::vector<Run> rs = runs(r, lo, hi);
  for (size_t i = 0; i < ms.size(); i++) {
    const MarkLine& f = ms[i].m;
    if (f.word != "trick" || !f.has("trick")) continue;
    Play p;
    p.trick = f.get("trick");
    p.made = true;
    p.run = (uint32_t)number(f.get("id"), 0);
    p.begin_us = ms[i].t_us;
    p.speed = number(f.get("speed"), -1);
    p.mirror = f.get("mirror") == "1";
    p.design = number(f.get("design"), -1);
    p.by = named(kilo_play_by_name, f.get("by"), KILO_PLAY_BY_OTHER);
    p.battery_mv = number(f.get("battery_mv"), -1);
    p.mode = f.get("mode");
    int64_t next = kNoTime, last = kNoTime;  // the next trick's MARK; the run's end record, its end MARK by then
    for (size_t k = i + 1; k < ms.size() && next == kNoTime; k++)
      if (ms[k].m.word == "trick") next = ms[k].t_us;
    if (p.run != 0)
      for (const Run& x : rs)
        if (x.id == p.run && x.end_us != kNoTime) last = x.end_us + kEndMarkUs;
    for (size_t k = i + 1; k < ms.size(); k++) {
      const Mark& x = ms[k];
      if (p.end_us != kNoTime) {  // ended: its watch MARK may come in the same moment
        if (x.m.word == "watch" && x.t_us <= p.end_us + kEndMarkUs && !p.has_verdict)
          p.verdict = verdict_of(x.m), p.has_verdict = true;
        if (x.t_us > p.end_us + kEndMarkUs) break;
        continue;
      }
      // (an older recorder wrote the end and the watch in the moment the next run began)
      if (next != kNoTime && x.t_us >= next && !(x.m.word == "end" || (x.m.word == "watch" && x.t_us == next))) break;
      if (x.m.word == "play" && p.play_us == kNoTime) {
        p.play_us = x.t_us;
      } else if (x.m.word == "stop" && p.stop_us == kNoTime) {
        p.stop_us = x.t_us;
      } else if (x.m.word == "watch") {
        p.verdict = verdict_of(x.m), p.has_verdict = true;
      } else if (x.m.word == "end" && (x.m.has("elapsed_ms") || (last != kNoTime && x.t_us <= last))) {
        p.end_us = x.t_us;
        p.reason = x.m.has("reason") ? string(x.m.get("reason")) : "?";
        p.why = x.m.get("why");
        p.elapsed_ms = whole(x.m.get("elapsed_ms"), -1);
        p.expected_ticks = whole(x.m.get("expected_ticks"), -1);
        p.end_battery_mv = whole(x.m.get("battery_mv"), -1);
      }
    }
    out.push_back(p);
  }
  // the plays the runs do not hold (the alive layer's, a recording without MARKs): the player's lines
  const std::vector<Line> ls = lines(r, lo, hi);
  plays_in_lines(ls, &out);
  fill_frames(ls, ms, &out);
  by_begin(&out);
  // the alive layer's asking (its MARK): the play's begin; where no play's lines follow, asked, not known to play
  for (const Mark& m : ms) {
    if (m.m.word != "alive") continue;
    Play* p = nullptr;
    for (Play& x : out)
      if (p == nullptr && x.run == 0 && x.begin_us == x.play_us && x.begin_us >= m.t_us && x.begin_us - m.t_us <= kNearUs) p = &x;
    if (p != nullptr) {
      p->begin_us = m.t_us;
    } else {
      Play a;
      a.trick = m.m.has("trick") ? string(m.m.get("trick")) : "alive";
      a.made = true;
      a.begin_us = m.t_us;
      out.push_back(a);
    }
  }
  by_begin(&out);
  return out;
}

// ---- the records ---------------------------------------------------------------------------------------------
namespace {

template <class T>
void put(Recording* r, int64_t t_us, uint8_t kind, const T& v, std::initializer_list<string_view> texts = {}) {
  r->make(t_us, kind, &v, sizeof v, texts);
}

// A key's outcome in the remote's words.
void outcome_of(string_view did, kilo_rec_key_t* k) {
  const string low = lower(did);
  k->reason = KILO_KEY_REASON_NONE;
  constexpr struct {
    const char* word;
    uint8_t outcome;
  } kBegins[] = {{"ignored", KILO_KEY_OUTCOME_IGNORED},     {"no action", KILO_KEY_OUTCOME_NO_ACTION},
                 {"dropped", KILO_KEY_OUTCOME_DROPPED},     {"cancelled", KILO_KEY_OUTCOME_CANCELLED},
                 {"replaced by", KILO_KEY_OUTCOME_REPLACED}};
  for (const auto& b : kBegins)
    if (starts(low, b.word)) {
      k->outcome = b.outcome;
      return;
    }
  if (!has(low, "refused") && !has(low, " failed") && !starts(low, "walk failed") && !has(low, "failed:")) {
    k->outcome = KILO_KEY_OUTCOME_DONE;
    return;
  }
  k->outcome = KILO_KEY_OUTCOME_REFUSED;
  constexpr struct {
    const char* word;
    uint8_t why;
  } kWhys[] = {{"laptop client", KILO_KEY_REASON_LAPTOP}, {"distance guard", KILO_KEY_REASON_DISTANCE_GUARD},
               {"usb power", KILO_KEY_REASON_USB_POWER},  {"frozen", KILO_KEY_REASON_FROZEN},
               {"gets him up", KILO_KEY_REASON_FALLEN},   {"telemetry", KILO_KEY_REASON_NO_BODY},
               {"battery", KILO_KEY_REASON_BATTERY},      {"walk failed", KILO_KEY_REASON_WALK}};
  for (const auto& w : kWhys)
    if (has(low, w.word)) {
      k->reason = w.why;
      return;
    }
  // the model refused the move: "<trick> refused: <why>"; the oldest minds' rear-up said "rear_up failed: <why>"
  k->reason = has(low, " refused: ") || has(low, "rear_up failed") ? KILO_KEY_REASON_MODEL : KILO_KEY_REASON_OTHER;
}

// "GRID (0xNN, label) repeat", and what follows it after `end` (a line's ": ", a MARK's nothing).
bool key_words(string_view s, string_view end, string_view* grid, uint16_t* arg, string_view* label, string_view* rest) {
  if (!take_to(&s, " (0x", grid) || has(*grid, " ")) return false;
  char* e;
  const string hex(s.substr(0, 8));
  *arg = (uint16_t)strtoul(hex.c_str(), &e, 16);
  if (e == hex.c_str()) return false;
  s.remove_prefix((size_t)(e - hex.c_str()));
  *label = {};
  const bool labelled = take(&s, ", ");
  for (size_t k = 0; k < s.size(); k++) {  // (a label may hold brackets: "hi (wave)")
    if (s[k] != ')' || (!labelled && k > 0)) continue;
    string_view t = s.substr(k + 1);
    const bool repeat = take(&t, " repeat");
    if (end.empty() ? !t.empty() : !take(&t, end)) continue;
    *label = s.substr(0, k);
    if (repeat) *arg |= 0x100;
    *rest = t;
    return true;
  }
  return false;
}

void key_line(Recording* r, const Line& g) {
  string_view s = g.text, grid, label, did;
  kilo_rec_key_t k{};
  uint16_t arg;
  if (!take(&s, "remote ") || !key_words(s, ": ", &grid, &arg, &label, &did)) return;
  k.arg = arg;
  outcome_of(did, &k);
  put(r, g.t_us, KILO_WALK_RECORD_KEY, k, {grid, label, did});
}

void state_line(Recording* r, const Line& g) {
  char from[24], to[24], asked[24];
  float pitch, roll;
  unsigned confidence;
  if (sscanf(g.text.c_str(), "state: %23s -> %23s (pitch %f roll %f, asked %23[^,], confidence %u)", from, to, &pitch, &roll,
             asked, &confidence) != 6)
    return;
  kilo_rec_state_t v{};
  v.state = named(kilo_estimate_state_name, to, 0);
  v.before = named(kilo_estimate_state_name, from, 0);
  v.asked = named(kilo_estimate_cmd_name, asked, 0);
  v.confidence = (uint8_t)confidence;
  v.pitch = a16(pitch);
  v.roll = a16(roll);
  put(r, g.t_us, KILO_WALK_RECORD_STATE, v);
}

void state_mark(Recording* r, const Mark& x) {
  kilo_rec_state_t v{};
  v.state = named(kilo_estimate_state_name, x.m.get("to"), 0);
  v.before = named(kilo_estimate_state_name, x.m.get("from"), 0);
  v.asked = named(kilo_estimate_cmd_name, x.m.get("asked"), 0);
  v.confidence = (uint8_t)number(x.m.get("confidence"), 0);
  v.pitch = (int16_t)number(x.m.get("pitch_a16"), 0);
  v.roll = (int16_t)number(x.m.get("roll_a16"), 0);
  put(r, x.t_us, KILO_WALK_RECORD_STATE, v);
}

void choice_line(Recording* r, const Line& g) {
  string_view s = g.text, chosen, why;
  uint32_t v[4];
  if (!take(&s, "behaviour: ") || !take_to(&s, " (", &chosen) || has(chosen, " ") || !take_to(&s, ") energy ", &why)) return;
  constexpr string_view kThen[4] = {"% curiosity ", "% sociability ", "% arousal ", "%"};
  for (int i = 0; i < 4; i++)
    if (!take(&s, &v[i]) || !take(&s, kThen[i])) return;
  const kilo_rec_choice_t c{(uint8_t)v[0], (uint8_t)v[1], (uint8_t)v[2], (uint8_t)v[3]};
  put(r, g.t_us, KILO_WALK_RECORD_CHOICE, c, {chosen, why});
}

// Each second: the link's line, the line errors' (when any), then the loop's.
struct LoopLines {
  kilo_rec_loop_t v;
  LoopLines() { memset(&v, 0xFF, sizeof v); }
  void line(Recording* r, const Line& g) {
    const char* t = g.text.c_str();
    unsigned a, b, c, d;
    const char* link = strstr(t, "decode errors ");
    if (link != nullptr && sscanf(link, "decode errors %u (crc %u cobs %u overflow %u)", &a, &b, &c, &d) == 4) {
      v.decode_errors = a, v.crc_errors = b, v.cobs_errors = c, v.overflow_errors = d;
    } else if (sscanf(t, "PL011 line errors: break %u overrun %u", &a, &b) == 2) {
      v.line_break = a, v.fifo_overruns = b, v.ring_full = 0;
    } else if (sscanf(t, "loop %u/s: period max %u mean %u us, work max %u", &a, &b, &c, &d) == 4) {
      kilo_rec_loop_t e = v;
      constexpr string_view kAsleep = "(light sleep)";
      e.passes = (uint16_t)a, e.period_max = b, e.period_mean = c, e.work_max = d;
      e.flags = g.text.size() >= kAsleep.size() && g.text.substr(g.text.size() - kAsleep.size()) == kAsleep
                    ? KILO_LOOP_FLAGS_LIGHT_SLEEP
                    : 0;
      put(r, g.t_us, KILO_WALK_RECORD_LOOP, e);
    }
  }
};

bool boot_line(Recording* r, const Line& g) {
  constexpr string_view kSays = "Kilo mind, build ";
  const size_t at = g.text.find(kSays);
  if (at == string::npos) return false;
  string_view s = string_view(g.text).substr(at + kSays.size());
  kilo_rec_boot_t b;
  memset(&b, 0xFF, sizeof b);
  b.build = (uint32_t)strtoul(string(s.substr(0, 8)).c_str(), nullptr, 16);
  s.remove_prefix(std::min<size_t>(8, s.size()));
  string marker;
  string_view note;
  while (take(&s, " (") && take_to(&s, ")", &note)) {
    if (starts(note, "KILO-MIND-")) continue;
    if (!marker.empty()) marker += "; ";
    marker += note;
  }
  const struct {
    string_view name;
    uint8_t* v;
  } options[] = {{"BEHAVIOUR=", &b.behaviour}, {"RECORD_SAVE=", &b.record_save}, {"LIGHT_SLEEP=", &b.light_sleep},
                 {"SOUND=", &b.sound},         {"MDNS=", &b.mdns},               {"BOOT_PROBE=", &b.boot_probe},
                 {"PLANNER_BENCH=", &b.planner_bench}};
  if (take(&s, ", options "))
    while (!s.empty()) {
      const string_view word = s.substr(0, s.find(' '));
      s.remove_prefix(std::min(word.size() + 1, s.size()));
      bool known = false;
      for (const auto& o : options) {
        uint32_t v;
        string_view w = word;
        if (take(&w, o.name) && take(&w, &v)) *o.v = (uint8_t)v, known = true;
      }
      if (!known) marker += (marker.empty() ? "" : "; ") + string(word);  // (an option no build has any more)
    }
  put(r, g.t_us, KILO_WALK_RECORD_BOOT, b, {marker});
  return true;
}

void pi_power_line(Recording* r, const Line& g) {
  string_view s = g.text;
  kilo_rec_pi_power_t p{};
  if (starts(s, "power: the Pi started again while the board kept its power")) {
    p.event = KILO_PI_POWER_EVENT_RESTARTED;
    put(r, g.t_us, KILO_WALK_RECORD_PI_POWER, p);
    return;
  }
  const size_t bits = g.text.find("(get_throttled 0x");
  if (!take(&s, "power: the Pi's supply: ") || bits == string::npos) return;
  p.throttled = (uint32_t)strtoul(g.text.c_str() + bits + 15, nullptr, 16);
  p.event = starts(s, "back, nothing now")  ? KILO_PI_POWER_EVENT_BACK
            : starts(s, "no under-voltage") ? KILO_PI_POWER_EVENT_FIRST
            : has(s, " between two looks")  ? KILO_PI_POWER_EVENT_BETWEEN
                                            : KILO_PI_POWER_EVENT_NOW;
  put(r, g.t_us, KILO_WALK_RECORD_PI_POWER, p);
}

bool hello_line(const Line& g, kilo_hello_t* h) {
  const size_t at = g.text.find("HELLO proto ");
  unsigned major, minor, build;
  char cause[24] = "";
  if (at == string::npos ||
      sscanf(g.text.c_str() + at, "HELLO proto %u.%u build %x reset %23[A-Z_]", &major, &minor, &build, cause) < 3)
    return false;
  *h = {};
  h->proto_major = (uint8_t)major;
  h->proto_minor = (uint8_t)minor;
  h->fw_build = build;
  h->reset_cause = named(kilo_reset_cause_name, cause, 0xFF);
  return true;
}

bool stats_line(const Line& g, kilo_stats_t* v) {
  unsigned up, over, tick, dropped, under, scale = 0;
  const size_t at = g.text.find("pose_dropped ");
  if (at == string::npos || sscanf(g.text.c_str(), "body STATS: uptime %u s overruns %u max tick %u us", &up, &over, &tick) != 3 ||
      sscanf(g.text.c_str() + at, "pose_dropped %u pose_underruns %u batt_scale %u pm", &dropped, &under, &scale) < 2)
    return false;
  *v = {};
  v->uptime_s = up;
  v->overruns = (uint16_t)over;
  v->max_tick_us = (uint16_t)tick;
  v->pose_dropped = (uint16_t)dropped;
  v->pose_underruns = (uint16_t)under;
  v->batt_scale_pm = (uint16_t)scale;
  return true;
}

// ---- the MARKs of runs, and of what the mind did ------------------------------------------------------------
// Each word stood for a record: its keys, and the record's fields they became.
struct Key {
  enum As : uint8_t { Number, Hex, Raw, Text };  // Raw: in the record's own steps; Text: one of its strings, in their order
  const char* key;
  const char* field = "";
  As as = Number;
  const char* (*names)(unsigned) = nullptr;  // an enum's value, by its name
};
struct Word {
  const char* word;
  const char* tells;  // the key that tells it from another line of the same word
  uint8_t kind;
  std::initializer_list<Key> keys;
};
using U8 = std::initializer_list<Key>;
const U8 kGoal = {{"pattern", "", Key::Text}, {"dir", "direction", Key::Number, kilo_walk_direction_name}, {"balance", "balance"},
                  {"speed_asked", "speed_asked"}, {"steer", "steer"}};
const U8 kTiming = {{"pattern", "", Key::Text}, {"pending", "", Key::Text}, {"tick", "tick"}, {"stopping", "stopping"},
                    {"dir", "direction", Key::Number, kilo_walk_direction_name}, {"swing_ticks", "swing_ticks"}, {"steer", "steer"},
                    {"speed", "speed"}, {"speed_set", "speed_set"}, {"stride_mm", "stride"}, {"period_ms", "period"},
                    {"stance_ms", "stance"}, {"cadence", "cadence"}};
// (in a recording without the typed records alone: the plays of those are plays_from_text's, their builds in no other line)
const Word kTrick = {"trick", "id", KILO_WALK_RECORD_PLAY_BEGIN,
                     {{"trick", "", Key::Text}, {"tid", "tid"}, {"frames", "frames"}, {"speed", "speed", Key::Raw}, {"mirror", "mirror"},
                      {"crc", "crc", Key::Hex}, {"design", "design"}, {"by", "by", Key::Number, kilo_play_by_name},
                      {"mode", "mode", Key::Number, kilo_mode_name}, {"battery_mv", "battery_mv"},
                      {"mind_build", "mind_build", Key::Hex}, {"body_build", "body_build", Key::Hex}}};
const Word kWords[] = {
    {"walk", "", KILO_WALK_RECORD_WALK_BEGIN,
     {{"epoch", "epoch"}, {"battery_mv", "battery_mv"}, {"mind_build", "mind_build", Key::Hex}, {"body_build", "body_build", Key::Hex},
      {"proto", "proto"}, {"servo_lag_ms", "servo_lag"}, {"servo_tau_ms", "servo_tau"}}},
    {"setup", "", KILO_WALK_RECORD_WALK_GOAL, kGoal},
    {"change", "", KILO_WALK_RECORD_WALK_GOAL, kGoal},
    {"queued", "", KILO_WALK_RECORD_WALK_GOAL, kGoal},
    {"stream", "", KILO_WALK_RECORD_WALK_TIMING, kTiming},
    {"timing", "", KILO_WALK_RECORD_WALK_TIMING, kTiming},
    {"stop", "tick", KILO_WALK_RECORD_WALK_STOP, {{"tick", "tick"}, {"quick", "quick"}, {"replanned", "replanned"}}},
    {"odometry", "", KILO_WALK_RECORD_WALK_ODOMETRY,
     {{"tick", "tick"}, {"ticks", "ticks"}, {"pushed_mm", "pushed"}, {"ground_frac", "ground_frac"}, {"travel_mm", "travel"},
      {"x_mm", "x"}, {"y_mm", "y"}}},
    {"error", "", KILO_WALK_RECORD_WALK_ERROR,
     {{"samples", "samples"}, {"offset_pitch_deg", "offset_pitch"}, {"offset_roll_deg", "offset_roll"}, {"lag_ms", "lag"},
      {"lag_quality", "lag_quality"}, {"spike_deg", "spike"}, {"corr_pitch_deg", "corr_pitch"}, {"corr_roll_deg", "corr_roll"}}},
    {"heading", "", KILO_WALK_RECORD_WALK_HEADING,
     {{"gait", "", Key::Text}, {"offset_known", "offset_known"}, {"at_bound", "at_bound"}, {"turned_deg", "turned"},
      {"held_s", "held"}, {"settled_dps", "settled_rate"}, {"plan_dps", "plan_rate"}, {"trim", "trim"}, {"own_dps", "own_rate"},
      {"gyro_offset_dps", "gyro_offset"}}},
    {"end", "ok", KILO_WALK_RECORD_WALK_END,
     {{"reason", "", Key::Text}, {"ok", "ok"}, {"streamed", "streamed"}, {"tick", "tick"}, {"sent", "sent"}, {"skipped", "skipped"},
      {"underruns", "underruns"}, {"max_behind", "max_behind"}, {"dropped_rx", "dropped_rx"}, {"holds", "holds"},
      {"catches", "catches"}, {"waits", "waits"}, {"min_margin_mm", "min_margin"}, {"clock_resets", "clock_resets"}}},
    {"measure", "", KILO_WALK_RECORD_MEASURE_BEGIN,
     {{"script", "script"}, {"tick0", "tick0"}, {"steps", "steps"}, {"max_ticks", "max_ticks"}, {"home_z", "home_z"},
      {"lift_mm", "lift"}, {"ticks_per_mm", "ticks_per_mm"}, {"battery_mv", "battery_mv"}, {"mind_build", "mind_build", Key::Hex},
      {"body_build", "body_build", Key::Hex}, {"com_x", "com_x"}, {"com_y", "com_y"}, {"com_z", "com_z"}, {"mass_g", "mass"},
      {"lag_ms", "servo_lag"}, {"tau_ms", "servo_tau"}}},
    {"step", "exp", KILO_WALK_RECORD_MEASURE_STEP, {{"exp", "", Key::Text}, {"phase", "", Key::Text}, {"i", "step"}, {"t", "at"}, {"tick", "tick"}}},
    {"base", "exp", KILO_WALK_RECORD_MEASURE_BASE,
     {{"exp", "", Key::Text}, {"settle_p", "settle_pitch"}, {"settle_r", "settle_roll"}, {"lifted_p", "lifted_pitch"},
      {"lifted_r", "lifted_roll"}, {"n", "readings"}}},
    {"tip", "exp", KILO_WALK_RECORD_MEASURE_TIP,
     {{"exp", "", Key::Text}, {"phase", "", Key::Text}, {"how", "", Key::Text}, {"seen", "at"}, {"x", "x"}, {"rise", "rise"}}},
    {"end", "tips", KILO_WALK_RECORD_MEASURE_END,
     {{"why", "", Key::Text}, {"reason", "reason", Key::Number, kilo_measure_end_name}, {"ticks", "ticks"}, {"sent", "sent"},
      {"late", "late"}, {"tips", "tips"}, {"battery_mv", "battery_mv"}}},
    {"sound", "name", KILO_WALK_RECORD_SOUND,
     {{"name", "", Key::Text}, {"asked", "", Key::Text}, {"why", "", Key::Text}, {"volume", "volume"}, {"ms", "length"}}},
    {"guard", "zone", KILO_WALK_RECORD_GUARD,
     {{"why", "", Key::Text}, {"gait", "", Key::Text}, {"zone", "zone", Key::Number, kilo_guard_zone_name},
      {"action", "action", Key::Number, kilo_guard_action_name}, {"mm", "range"}, {"raw", "raw"}, {"blue", "blue"}, {"red", "red"},
      {"floor_from", "floor_from"}, {"v", "speed"}}},
    {"intent", "goal", KILO_WALK_RECORD_INTENT,
     {{"why", "", Key::Text}, {"goal", "goal", Key::Number, kilo_estimate_state_name},
      {"state", "state", Key::Number, kilo_estimate_state_name}, {"steps", "steps"}, {"failed", "failed"}, {"ms", "took"}}},
    {"intent", "step", KILO_WALK_RECORD_INTENT_STEP,
     {{"move", "", Key::Text}, {"step", "step"}, {"from", "state", Key::Number, kilo_estimate_state_name},
      {"ended", "state", Key::Number, kilo_estimate_state_name}, {"to", "to", Key::Number, kilo_estimate_state_name},
      {"meant", "to", Key::Number, kilo_estimate_state_name}, {"play", "play"}}},
    {"intent", "try", KILO_WALK_RECORD_GET_UP,
     {{"still", "", Key::Text}, {"catch", "", Key::Text}, {"try", "try_n"}, {"windup", "windup"}, {"from", "start"},
      {"best", "best"}, {"catch_ms", "catch_wait"}}},
    {"intent", "joint", KILO_WALK_RECORD_TRAVEL,
     {{"move", "", Key::Text}, {"frame", "frame"}, {"joint", "joint"}, {"asked", "asked"}, {"reaches_x10", "reached", Key::Raw}}},
};

// A record's fields by name, as the spec lays them out.
struct Fields {
  const LayoutRow* l;
  uint8_t b[128] = {};
  explicit Fields(uint8_t kind) : l(layout_of(kind)) {}
  void raw(const char* name, double v) {
    for (int k = 0; k < l->n; k++) {
      const FieldRow& f = l->fields[k];
      if (strcmp(f.name, name) != 0) continue;
      const int64_t n = llround(v);
      memcpy(b + f.at, &n, f.type == 'b' || f.type == 'B' ? 1 : f.type == 'h' || f.type == 'H' ? 2 : 4);
    }
  }
  void set(const char* name, double v) {
    for (int k = 0; k < l->n; k++)
      if (strcmp(l->fields[k].name, name) == 0) raw(name, v / l->fields[k].factor);
  }
};

void put_word(Recording* r, int64_t t_us, uint32_t run, const Word& w, const MarkLine& m) {
  Fields f(w.kind);
  std::vector<string_view> texts;
  f.raw("run", run);
  if (w.kind == KILO_WALK_RECORD_WALK_GOAL) {
    f.raw("step", m.word == "setup" ? KILO_WALK_GOAL_STEP_SETUP : m.word == "change" ? KILO_WALK_GOAL_STEP_CHANGE : KILO_WALK_GOAL_STEP_QUEUED);
    f.raw("speed_asked", -1);
  } else if (w.kind == KILO_WALK_RECORD_WALK_TIMING) {
    f.raw("begins", m.word == "stream");
  } else if (w.kind == KILO_WALK_RECORD_WALK_ERROR) {
    f.raw("has_lag", m.has("lag_ms"));
  } else if (w.kind == KILO_WALK_RECORD_WALK_HEADING) {
    f.raw("turning", m.get("motion") == "turning"), f.raw("settled", m.has("settled_dps") && m.has("plan_dps"));
  } else if (w.kind == KILO_WALK_RECORD_WALK_END) {
    f.raw("min_margin", INT16_MIN);
  } else if (w.kind == KILO_WALK_RECORD_WALK_BEGIN) {
    f.raw("epoch", -1);
  } else if (w.kind == KILO_WALK_RECORD_PLAY_BEGIN) {
    f.raw("by", KILO_PLAY_BY_OTHER), f.raw("mode", 0xFF);
  } else if (w.kind == KILO_WALK_RECORD_MEASURE_END) {
    f.raw("streamed", 1);
  } else if (w.kind == KILO_WALK_RECORD_GUARD) {
    f.raw("on", 1), f.raw("range", -1);
  } else if (w.kind == KILO_WALK_RECORD_INTENT_STEP) {
    f.raw("ended", m.has("ended"));
  } else if (w.kind == KILO_WALK_RECORD_GET_UP) {
    f.raw("judged", m.has("result")), f.raw("up", m.get("result") == "up"), f.raw("left", m.get("side") == "left");
  }
  for (const Key& k : w.keys) {
    const string v(m.get(k.key));
    char* e;
    if (k.as == Key::Text) {
      texts.push_back(m.get(k.key));
    } else if (k.as == Key::Hex) {
      f.raw(k.field, (double)strtoul(v.c_str(), nullptr, 16));
    } else if (k.names != nullptr) {
      if (m.has(k.key)) f.raw(k.field, named(k.names, v, 0));
    } else if (const double n = strtod(v.c_str(), &e); e != v.c_str() && *e == 0 && isfinite(n)) {
      k.as == Key::Raw ? f.raw(k.field, n) : f.set(k.field, n);
    }
  }
  string joined;
  for (size_t k = 0; k < texts.size(); k++) joined += (k ? string(1, 0) : string()) + string(texts[k]);
  r->make(t_us, w.kind, f.b, f.l->size, {joined});
}

// "intent pop try=1 ..", "sound play name=..", "guard decides: zone=.. .. state=why": a word or two before the keys, and
// the reason after its colon or at "state=" or "who=".
string plain(string_view text) {
  string s(text);
  if (starts(s, "guard zone=") || starts(s, "guard decides: ") || starts(s, "guard action=")) {
    size_t why = s.find(" state=");
    if (starts(s, "guard decides: ")) s.replace(0, 15, "guard "), why = s.find(" state=");
    if (why != kNone) s.replace(why, 7, " why=");
    else if (starts(s, "guard action=") && (why = s.find(": ")) != kNone) s.replace(why, 2, " why=");
    return s;
  }
  const size_t eq = s.find('='), from = s.rfind(' ', eq);
  if (eq != kNone && from != kNone && (starts(s, "sound ") || starts(s, "intent "))) s.erase(s.find(' '), from - s.find(' '));
  if (starts(s, "intent goal=") && (s.find(" who=") != kNone)) {
    const size_t who = s.find(" who="), end = s.find(" state=", who);
    if (end != kNone) s = s.substr(0, who) + s.substr(end) + " why=" + s.substr(who + 5, end - who - 5);
  }
  return s;
}

// The records the runs' MARKs, and the mind's lines of what it did, stand for.
void words(Recording* r, const std::vector<std::pair<int64_t, string>>& marks, bool any_marks) {
  struct Frames {  // one play's
    uint32_t run;
    string dur, hold, loop, names;
    int64_t t_us = kNoTime, play_us = kNoTime;
    int32_t tick = 0, speed = 64;
  };
  std::vector<Frames> frames;
  std::map<uint32_t, string> with;  // a run's fields told on lines of their own: the walk's result, the model's
  std::vector<Run> begun;
  for (const Run& x : runs(*r))
    if (x.begin_us != kNoTime) begun.push_back(x);
  std::sort(begun.begin(), begun.end(), [](const Run& a, const Run& b) { return a.begin_us < b.begin_us; });
  size_t b = 0;
  uint32_t run = 0;
  struct Waits {
    int64_t t_us;
    uint32_t run;
    string text;
  };
  std::vector<Waits> begins;  // (the model's numbers follow them)
  const auto add = [&](int64_t t, uint32_t in, const string& text) {
    const MarkLine m = parse_mark(text);
    for (const Word& w : kWords)
      if (m.word == w.word && (w.tells[0] == 0 || m.has(w.tells))) {
        put_word(r, t, in, w, m);
        return;
      }
  };
  // A play's own, its run's or none (the alive layer's small moves, between the runs).
  const auto play = [&](int64_t t) -> Frames& {
    const bool over = b > 0 && begun[b - 1].id == run && begun[b - 1].end_us != kNoTime && t > begun[b - 1].end_us;
    const uint32_t in = over ? 0 : run;
    if (frames.empty() || frames.back().run != in || frames.back().play_us != kNoTime) frames.push_back({in, {}, {}, {}, {}});
    return frames.back();
  };
  for (const auto& [t, text] : marks) {
    for (; b < begun.size() && begun[b].begin_us <= t; b++) run = begun[b].id;
    const MarkLine m = parse_mark(text);
    const string_view word = m.word;
    if ((word == "walk" || word == "trick" || word == "measure") && m.has("id")) run = (uint32_t)number(m.get("id"), 0);
    if (!any_marks && word != "sound" && word != "guard" && word != "intent" && word != "signal") continue;
    if (word == "walk" || word == "measure") {
      begins.push_back({t, run, text});
    } else if (word == "model" || word == "result") {
      if (word == "result" || m.has("servo_lag_ms") || m.has("com_x")) with[run] += text.substr(word.size());
    } else if (word == "frames" || word == "path") {
      Frames& f = play(t);
      if (f.t_us == kNoTime) f.t_us = t;
      for (auto [key, to] : {std::pair{"dur", &f.dur}, {"hold", &f.hold}, {"loop", &f.loop}, {"names", &f.names}})
        if (m.has(key)) *to = m.get(key);
    } else if (word == "play") {
      Frames& f = play(t);
      f.play_us = t, f.tick = number(m.get("tick"), 0), f.speed = number(m.get("speed"), 64);
    } else if (word == "end" && m.has("ok")) {
      add(t, run, "end" + with[run] + text.substr(3));
    } else if (word == "signal") {
      const string_view rest = string_view(text).substr(7);
      const kilo_rec_signal_t s{};
      put(r, t, KILO_WALK_RECORD_SIGNAL, s, {rest.substr(0, rest.find(' ')), m.get("why")});
    } else if (text == "guard on" || text == "guard off") {
      kilo_rec_guard_t g{};
      g.event = KILO_GUARD_EVENT_SWITCHED, g.on = text == "guard on", g.range = -1;
      put(r, t, KILO_WALK_RECORD_GUARD, g);
    } else {
      const uint32_t at = (uint32_t)r->items().size();
      add(t, run, plain(text));
      if (r->items().size() == at) continue;
      if (word == "guard") r->raw(at)[0] = starts(text, "guard zone") ? KILO_GUARD_EVENT_ZONE : starts(text, "guard decides") ? KILO_GUARD_EVENT_DECIDED : KILO_GUARD_EVENT_ACTED;
      if (starts(text, "intent end="))
        r->raw(at)[0] = starts(text, "intent end=reached") ? KILO_INTENT_EVENT_REACHED
                         : starts(text, "intent end=cancelled") ? KILO_INTENT_EVENT_CANCELLED : KILO_INTENT_EVENT_GAVE_UP;
    }
  }
  for (const Waits& w : begins) add(w.t_us, w.run, w.text + with[w.run]);
  for (const Frames& f : frames) {
    const auto list = [](string_view s) {
      std::vector<string> out;
      for (string_view one; !s.empty(); out.push_back(string(one)))
        if (!take_to(&s, ",", &one)) one = s, s = {};
      return out;
    };
    const auto dur = list(f.dur), hold = list(f.hold), loop = list(f.loop);
    auto names = list(f.names);
    if (names.size() == 1 && dur.size() > 1) names.clear();  // (names with spaces in them: the line lost the rest)
    for (size_t k = 0; k < dur.size(); k++) {
      const kilo_rec_play_frame_t p = {f.run, (uint8_t)k, (uint16_t)number(dur[k], 0), (uint16_t)(k < hold.size() ? number(hold[k], 0) : 0)};
      put(r, f.t_us, KILO_WALK_RECORD_PLAY_FRAME, p, {k < names.size() ? string_view(names[k]) : string_view()});
    }
    if (f.play_us == kNoTime) continue;
    kilo_rec_play_start_t p = {f.run, (uint16_t)f.tick, (uint8_t)f.speed, 0, 0, 0};
    if (loop.size() == 3) p.loop_start = (uint8_t)number(loop[0], 0), p.loop_end = (uint8_t)number(loop[1], 0), p.repeats = (uint8_t)number(loop[2], 0);
    put(r, f.play_us, KILO_WALK_RECORD_PLAY_START, p);
  }
}

// Light sleep, a restart asked for, the board's flash: the lines that say them.
void other_lines(Recording* r, const std::vector<Line>& ls, bool activity) {
  constexpr size_t kLast = 40;  // a restart is asked for in a boot's last lines
  for (size_t k = 0; k < ls.size(); k++) {
    const string_view s = ls[k].text;
    const string low = lower(s);
    if (!activity && (starts(s, "power: light sleep (") || starts(s, "power: awake ("))) {
      kilo_now_activity_t a{};
      if (starts(s, "power: light")) a.flags = KILO_ACTIVITY_FLAGS_ASLEEP;
      put(r, ls[k].t_us, KILO_WALK_RECORD_ACTIVITY, a);
    }
    const size_t update = low.find("update");
    const bool updated = update != kNone && (low.find("done", update) != kNone || low.find("reboot", update) != kNone);
    if (k + kLast >= ls.size() && (has(low, "asked for a reboot") || starts(low, "rebooting (") || updated)) {
      const kilo_rec_restart_t v = {(uint8_t)(updated ? KILO_RESTART_BY_UPDATE : KILO_RESTART_BY_LAPTOP), 0};
      put(r, ls[k].t_us, KILO_WALK_RECORD_RESTART, v);
    }
    if (starts(s, "boot flash check: ")) {
      const uint8_t outcome = has(s, "nothing to do")     ? KILO_FLASH_OUTCOME_NOTHING
                              : has(s, ": no flash")      ? KILO_FLASH_OUTCOME_SAME
                              : has(s, "NOT flashing:")   ? KILO_FLASH_OUTCOME_REFUSED
                              : has(s, "the flash FAILED") ? KILO_FLASH_OUTCOME_FAILED
                              : has(s, "flashed build ")  ? KILO_FLASH_OUTCOME_FLASHED
                                                          : 255;
      if (outcome == 255) continue;
      kilo_rec_flash_t f{};
      f.by = KILO_FLASH_BY_CARD, f.outcome = outcome;
      put(r, ls[k].t_us, KILO_WALK_RECORD_FLASH, f, {s.substr(18)});
    }
  }
}

}  // namespace

void make_typed_records(Recording* r) {
  const std::vector<Line> ls = lines(*r, INT64_MIN, INT64_MAX);
  bool hellos = false, stats = false, state_marks = false, booted = false, activity = false;
  std::vector<std::pair<int64_t, string>> ms;  // (copied out: making a record moves the bytes)
  for (const Item& i : r->items()) {
    hellos = hellos || (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_HELLO);
    stats = stats || (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_STATS);
    activity = activity || i.kind == KILO_WALK_RECORD_ACTIVITY;
    if (i.kind == KILO_WALK_RECORD_MARK) ms.push_back({i.t_us, string(r->chars(i))});
  }
  const bool any_marks = !ms.empty();
  if (!any_marks)
    for (const Line& g : ls) ms.push_back({g.t_us, g.text});
  words(r, ms, any_marks);
  other_lines(r, ls, activity);
  if (r->typed()) return;
  for (const auto& [t, text] : ms) {
    const MarkLine m = parse_mark(text);
    if (m.word == "state" && m.has("to")) state_mark(r, {t, m}), state_marks = true;
    if (any_marks && m.word == kTrick.word && m.has(kTrick.tells)) put_word(r, t, (uint32_t)number(m.get("id"), 0), kTrick, m);
    if (!any_marks || m.word != "key") continue;  // a key's arrival inside a run
    string_view grid, label, rest;
    uint16_t arg;
    if (!key_words(m.get("text"), "", &grid, &arg, &label, &rest)) continue;
    kilo_rec_key_t k{};
    k.arg = arg;
    k.outcome = KILO_KEY_OUTCOME_ACCEPTED;
    put(r, t, KILO_WALK_RECORD_KEY, k, {grid, label, ""});
  }
  LoopLines loop;
  for (const Line& g : ls) {
    key_line(r, g);
    if (!state_marks) state_line(r, g);
    choice_line(r, g);
    loop.line(r, g);
    if (!booted) booted = boot_line(r, g);
    pi_power_line(r, g);
    kilo_hello_t h;
    kilo_stats_t v;
    if (!hellos && hello_line(g, &h)) r->make(g.t_us, KILO_WALK_RECORD_RX, &h, sizeof h, {}, KILO_MSG_HELLO);
    if (!stats && stats_line(g, &v)) r->make(g.t_us, KILO_WALK_RECORD_RX, &v, sizeof v, {}, KILO_MSG_STATS);
  }
}

}  // namespace recording
}  // namespace kilo
