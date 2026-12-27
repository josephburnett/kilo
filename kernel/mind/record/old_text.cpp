#include "record/old_text.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <algorithm>
#include <map>
#include "proto/kilo_names.h"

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

kilo_rec_play_verdict_t verdict_of(const MarkLine& m) {
  auto num = [&](string_view key, int32_t none = 0) { return number(m.get(key), none); };
  auto tenths = [&](string_view key) { return a16(num(key) / 10.0); };
  kilo_rec_play_verdict_t v{};
  v.off_balance = m.get("off_balance") == "1";
  v.refused = m.get("refused") == "1";
  v.reached = (uint8_t)num("reached", 0xFF);
  if (m.has("worst")) {
    v.has_worst = 1;
    v.worst = tenths("worst");
    v.worst_at_ms = (uint32_t)num("at_ms");
    v.worst_frame = (uint8_t)num("frame");
    v.roll = tenths("roll");
    v.model_roll = tenths("model_roll");
    v.nose_up = tenths("nose_up");
    v.model_nose_up = tenths("model_nose_up");
  }
  if (m.has("load")) {
    v.predicted = 1;
    v.load = (uint16_t)num("load");
    v.over = (uint16_t)num("over");
    v.overload = m.get("overload") == "1";
    v.adapted = (uint8_t)num("adapted");
    v.load_joint = (int8_t)num("joint", -1);
    v.load_frame = (uint8_t)num("load_frame", 0xFF);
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
    if (p.play_us == kNoTime || (p.has_verdict && p.verdict.reached != 0xFF && p.verdict.load_frame != 0xFF)) continue;
    const int64_t end = p.end_us != kNoTime ? p.end_us : INT64_MAX;
    string_view names;
    for (const Mark& m : ms)
      if (names.empty() && m.t_us >= p.begin_us && m.t_us <= end && m.m.word == "path") names = m.m.get("names");
    bool load = p.verdict.load_frame != 0xFF, landed = p.verdict.reached != 0xFF;
    for (const Line& g : in) {
      if (g.t_us < p.begin_us || g.t_us > end) continue;
      string_view s = g.text, frame, skip;
      uint32_t n;
      if (!load && take_to(&s, "servo load: ", &skip) && take_to(&s, ", frame ", &skip) && take(&s, &n) && starts(s, ")"))
        p.verdict.load_frame = (uint8_t)n, load = true;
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

bool restart_asked(const Recording& r) {
  constexpr size_t kLast = 40;
  std::vector<Line> ls = lines(r, INT64_MIN, INT64_MAX);
  for (size_t k = ls.size() > kLast ? ls.size() - kLast : 0; k < ls.size(); k++) {
    const string low = lower(ls[k].text);
    const size_t update = low.find("update");
    if (has(low, "asked for a reboot") || starts(low, "rebooting (") ||
        (update != kNone && (low.find("done", update) != kNone || low.find("reboot", update) != kNone)))
      return true;
  }
  return false;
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

}  // namespace

void make_typed_records(Recording* r) {
  const std::vector<Line> ls = lines(*r, INT64_MIN, INT64_MAX);
  bool hellos = false, stats = false, state_marks = false, booted = false;
  for (const Item& i : r->items()) {
    hellos = hellos || (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_HELLO);
    stats = stats || (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_STATS);
  }
  std::vector<Mark> ms;
  for (Mark& m : marks(*r, INT64_MIN, INT64_MAX)) {
    // (copied out: making a record moves the bytes the MARKs are views of)
    if (m.m.word == "state" && m.m.has("to")) state_marks = true;
    if (m.m.word == "state" || m.m.word == "key") ms.push_back(m);
  }
  std::vector<std::vector<string>> kept;
  for (Mark& m : ms) {
    kept.emplace_back();
    kept.back().reserve(1 + 2 * m.m.fields.size());
    auto keep = [&](string_view* v) {
      kept.back().emplace_back(*v);
      *v = kept.back().back();
    };
    keep(&m.m.word);
    for (Pair& p : m.m.fields) keep(&p.key), keep(&p.value);
  }
  for (const Mark& m : ms) {
    if (m.m.word == "state" && m.m.has("to")) state_mark(r, m);
    if (m.m.word != "key") continue;  // a key's arrival inside a run
    string_view grid, label, rest;
    uint16_t arg;
    if (!key_words(m.m.get("text"), "", &grid, &arg, &label, &rest)) continue;
    kilo_rec_key_t k{};
    k.arg = arg;
    k.outcome = KILO_KEY_OUTCOME_ACCEPTED;
    put(r, m.t_us, KILO_WALK_RECORD_KEY, k, {grid, label, ""});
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
