#include "record/recorder.h"
#include "link/names.h"
#include "proto/kilo_names.h"
#include "util/fmt.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {
namespace record {

namespace {

using planner::real;

// One MARK line, "word key=value key=value ...", built a field at a time.
// Out of line: a walk's start writes some sixty fields, which inlined cost
// the image tens of KB.
class Line {
 public:
  explicit Line(const char* word) __attribute__((noinline));
  void num(const char* key, int v) __attribute__((noinline));
  void unum(const char* key, unsigned v) __attribute__((noinline));
  void hex(const char* key, unsigned v) __attribute__((noinline));
  void str(const char* key, const char* v) __attribute__((noinline));
  // A real with this many decimals (1..3); "nan", "inf", "-inf" past +-2e6.
  void fixed(const char* key, real v, int decimals) __attribute__((noinline));
  const char* text() const { return buf_; }

 private:
  char buf_[250];
  size_t n_;
};

Line::Line(const char* word) { n_ = format(buf_, sizeof buf_, "%s", word); }
void Line::num(const char* key, int v) { n_ += format(buf_ + n_, sizeof buf_ - n_, " %s=%d", key, v); }
void Line::unum(const char* key, unsigned v) { n_ += format(buf_ + n_, sizeof buf_ - n_, " %s=%u", key, v); }
void Line::hex(const char* key, unsigned v) { n_ += format(buf_ + n_, sizeof buf_ - n_, " %s=%08x", key, v); }
void Line::str(const char* key, const char* v) { n_ += format(buf_ + n_, sizeof buf_ - n_, " %s=%s", key, v); }

void Line::fixed(const char* key, real v, int decimals) {
  if (v != v) return str(key, "nan");
  if (v > (real)2e6 || v < (real)-2e6) return str(key, v > 0 ? "inf" : "-inf");
  n_ += format(buf_ + n_, sizeof buf_ - n_, " %s=", key);
  n_ += format_fixed(buf_ + n_, sizeof buf_ - n_, planner::fixed_i(v, decimals), decimals);  // |n| < 2e9
}

int16_t a16(real deg) {
  long v = (long)planner::round_i(to_a16(deg));
  return (int16_t)(v < -32767 ? -32767 : v > 32767 ? 32767 : v);
}

int16_t mm10(real mm) {
  if (mm != mm || mm > (real)3276 || mm < (real)-3276) return -32768;  // none, or off the scale
  return (int16_t)planner::round_i(mm * 10);
}

// the player's DoneReason is the record's play_end (spec enums.play_end)
static_assert((int)tricks::kDone == KILO_PLAY_END_DONE && (int)tricks::kStopped == KILO_PLAY_END_STOPPED &&
                  (int)tricks::kPreempted == KILO_PLAY_END_PREEMPTED && (int)tricks::kFell == KILO_PLAY_END_FELL,
              "DoneReason is enums.play_end");

constexpr uint64_t kKeyRecentUs = 5000000;  // a trick started this soon after a remote key: by=remote

}  // namespace

void NamedCounts::add(const char* name) {
  total_++;
  if (name == nullptr) name = "?";
  // the key: the text up to a ':', '(' or digit, spaces as '_', at most kNameMax - 1 characters
  char key[kNameMax];
  uint32_t k = 0;
  for (; k < kNameMax - 1 && name[k] != '\0' && name[k] != ':' && name[k] != '(' && !(name[k] >= '0' && name[k] <= '9');
       k++)
    key[k] = name[k] == ' ' ? '_' : name[k];
  while (k > 0 && key[k - 1] == '_') k--;
  if (k == 0) key[k++] = '?';
  key[k] = '\0';
  for (uint32_t i = 0; i < n_; i++) {
    uint32_t j = 0;
    while (key[j] != '\0' && key[j] == names_[i][j]) j++;
    if (key[j] == names_[i][j]) {
      counts_[i]++;
      return;
    }
  }
  if (n_ == kSlots) {
    other_++;
    return;
  }
  for (uint32_t j = 0; j <= k; j++) names_[n_][j] = key[j];
  counts_[n_++] = 1;
}

Recorder::Recorder(Clock& clock, const SerialLink& link) : clock_(clock), link_(link) {}

void Recorder::attach(uint8_t* storage, uint32_t bytes, uint32_t mind_build) {
  mind_build_ = mind_build;
  flight_.attach(storage, bytes);
}

// ---- runs ---------------------------------------------------------------------------------

Run* Recorder::run(uint32_t id) {
  for (uint32_t i = 0; i < n_runs_; i++) {
    Run& r = runs_[(head_ + i) % kMaxRuns];
    if (r.id == id) return &r;
  }
  return nullptr;
}

const Run* Recorder::find(uint32_t id) const { return const_cast<Recorder*>(this)->run(id); }

const Run* Recorder::run_after(uint32_t after) const {
  for (uint32_t i = 0; i < n_runs_; i++) {
    const Run& r = runs_[(head_ + i) % kMaxRuns];
    if (r.id > after) return &r;  // ids grow with the index order
  }
  return nullptr;
}

Run* Recorder::begin_run(uint8_t kind, uint64_t now) {
  if (n_runs_ == kMaxRuns) {  // the oldest entry goes (its blocks may still be in the stream)
    head_ = (head_ + 1) % kMaxRuns;
    n_runs_--;
  }
  Run& r = runs_[(head_ + n_runs_++) % kMaxRuns];
  mem_zero(&r, sizeof r);
  r.id = next_id_++;
  r.kind = kind;
  r.flags = KILO_WALK_FLAGS_RECORDING | (kind == KILO_RUN_KIND_TRICK ? KILO_WALK_FLAGS_TRICK : 0);
  r.start_us = now;
  runs_changed_++;
  run_mark(r.id, kind, KILO_RUN_EVENT_BEGIN, now);
  return &r;
}

void Recorder::end_run(uint32_t id, uint64_t now) {
  Run* r = run(id);
  if (r == nullptr) return;
  r->end_us = now;
  run_mark(id, r->kind, KILO_RUN_EVENT_END, now);
  last_end_us_ = now;
  if (now + kPostRollUs > tail_end_us_) tail_end_us_ = now + kPostRollUs;
  runs_changed_++;
}

bool Recorder::span(const Run& r, uint32_t* first_seq, uint32_t* last_seq) const {
  if ((r.flags & KILO_WALK_FLAGS_RECORDING) || r.end_us == 0 || flight_.empty()) return false;
  uint64_t a = r.start_us > kPreRollUs ? r.start_us - kPreRollUs : 0;
  uint32_t f = flight_.seq_at(a), l = flight_.seq_at(r.end_us + kPostRollUs);
  if (flight_.t0(f) > r.start_us && flight_.first_seq() > 0) return false;  // its start is overwritten
  *first_seq = f;
  *last_seq = l;
  return true;
}

// What the watch saw of a play that is over (PLAY_VERDICT): how far off the model's attitude he got at most,
// whether that was OFF BALANCE (the trick stopped) or the model refused the trick, the servo load it
// predicted (the seconds past hold_kgcm), which servo (canonical id, as played), in the move into which
// frame, and the least margin the model gave it; how far the play got (the furthest frame begun before a
// stop). kilo.logs.learn reads them: the servos' strength against the pack's voltage, the margin that
// separates the plays that held from those that fell; kilo.logs.battery counts the dip of a play stopped
// past the load's frame.
void Recorder::verdict(const tricks::PlayResult& r, uint64_t now) {
  if (!r.has_worst && !r.refused) return;
  kilo_rec_play_verdict_t v = {};
  v.run = trick_;
  v.off_balance = r.off_balance ? 1 : 0;
  v.refused = r.refused ? 1 : 0;
  v.reached = r.reached;
  if (r.has_worst) {
    v.has_worst = 1;
    v.worst = r.worst.d;
    v.worst_roll_axis = r.worst.roll_axis ? 1 : 0;
    v.worst_frame = r.worst.frame;
    v.worst_at_ms = r.worst.at_ms;
    v.roll = r.worst.roll;
    v.model_roll = r.worst.roll_model;
    v.nose_up = r.worst.nose;
    v.model_nose_up = r.worst.nose_model;
  }
  if (r.predicted) {
    v.predicted = 1;
    v.load = (uint16_t)(r.load_kgcm * 100 + 0.5f);
    v.over = (uint16_t)(r.over_s * 100 + 0.5f);
    v.overload = r.overload ? 1 : 0;
    v.adapted = r.adapted;
    v.load_joint = (int8_t)r.load_joint;
    v.load_frame = r.load_frame;
    v.margin = (int16_t)planner::round_i(r.margin_mm * 10);
  }
  typed_at(now, KILO_WALK_RECORD_PLAY_VERDICT, &v, sizeof v, trick_name_);
}

// The play stopped (PLAY_STOP): the watch's why, or a stop asked (by a newer key's move: REPLACED); the landing
// when it took one.
void Recorder::stop_record(const tricks::TrickPlayer& p, uint64_t now) {
  const tricks::PlayResult& r = p.result();
  kilo_rec_play_stop_t s = {};
  s.run = trick_;
  s.cause = r.guard != nullptr ? (uint8_t)KILO_STOP_CAUSE_WATCH : r.stop_cause;
  s.off_balance = r.off_balance ? 1 : 0;
  uint8_t from = 0, to = 0;
  s.landing = p.landing(&from, &to) ? 1 : 0;
  s.land_from = s.landing ? from : 0xFF;
  s.land_to = s.landing ? to : 0xFF;
  typed_at(now, KILO_WALK_RECORD_PLAY_STOP, &s, sizeof s, trick_name_, r.guard != nullptr ? r.guard : "");
}

// Each reading the watch compared (WATCH), right after the TELEMETRY it judged.
void Recorder::watch_sample(const tricks::TrickPlayer& p, uint64_t now) {
  if (p.watch_samples() == watch_seen_) return;
  watch_seen_ = p.watch_samples();
  if (!following() || !p.watch().has_sample()) return;
  const tricks::GuardWatch::Sample& x = p.watch().sample();
  kilo_rec_watch_t w;
  w.tick = p.watch_tick();
  w.watch_ms = x.watch_ms;
  w.frame = x.frame;
  w.flags = x.flags;
  w.nose_model = x.nose_model;
  w.roll_model = x.roll_model;
  w.ahead_roll = x.ahead[0];
  w.ahead_pitch = x.ahead[1];
  w.room_roll = x.room[0];
  w.room_pitch = x.room[1];
  w.over = x.over;
  flight_.append(KILO_WALK_RECORD_WATCH, now, &w, sizeof w);
}

void Recorder::poll(const tricks::TrickPlayer& p) {
  uint64_t now = clock_.now_us();
  const tricks::PlayResult& r = p.result();
  if (r.play != 0 && r.play != trick_play_) {  // a new play
    if (following()) {
      // the one recorded ended and the next began in the same pass: how it ended (the player keeps it);
      // still running when the next began: FAILED
      const tricks::PlayResult& q = p.previous();
      if (q.play == trick_play_ && q.state == tricks::PlayState::Done) {
        verdict(q, now);
        end_trick(q.reason, q.guard != nullptr ? q.guard : "", q.elapsed_ms, q.expected_ticks, now);
      } else if (q.play == trick_play_ && q.state == tricks::PlayState::Failed) {
        verdict(q, now);
        end_trick(q.refused ? KILO_PLAY_END_REFUSED : KILO_PLAY_END_FAILED, q.error != nullptr ? q.error : "?", 0,
                  q.expected_ticks, now);
      } else {
        end_trick(KILO_PLAY_END_FAILED, "another play began", 0, 0, now);
      }
    }
    const tricks::Trick* t = p.trick();
    if (t != nullptr && (str_eq(t->name, "alive_sit") || str_eq(t->name, "alive_stand"))) {
      // the alive layer's small moves (behaviour/alive.h, every few seconds): a play, not a run (run 0)
      // (the random mode's tricks, alive_pee_sit and the rest, are runs like any trick)
      trick_play_ = r.play;
      alive_ = true;
      play_marked_ = false;
      stop_marked_ = false;
      trick_name_ = t->name;
      play_begin(t->name, 0, r.play, now, t, p.speed(), p.mirrored());
    } else {
      begin_trick(p, now);
    }
  }
  judge(p, now);
  watch_sample(p, now);
  if (following()) {
    bool acked = p.playing() || (r.state == tricks::PlayState::Done);
    if (acked && !play_marked_) {
      play_marked_ = true;
      Line l("play");
      l.unum("speed", p.speed());
      l.unum("tick", p.base_tick());
      Run* run_ = run(trick_);
      // (the play may have begun in the pass that opened the run: never before the run's start)
      uint64_t at = p.played_at_us() != 0 ? p.played_at_us() : now;
      if (run_ != nullptr && at < run_->start_us) at = run_->start_us;
      mark_line(l.text(), at);
      if (run_ != nullptr) run_->flags |= KILO_WALK_FLAGS_STREAMED;
      model_marks(p, at);
    }
    if (play_marked_ && !stop_marked_ && p.stopped()) {
      // from here the keys are the stop's (the landing's planned way down, or the way back to the end
      // posture), no longer the frames at their times from the play
      stop_marked_ = true;
      stop_record(p, now);
    }
    bool over = r.state == tricks::PlayState::Done || r.state == tricks::PlayState::Failed;
    if (over && !stop_marked_ && r.state == tricks::PlayState::Done && r.reason == tricks::kStopped) {
      stop_marked_ = true;  // stopped before a key went out: its stop all the same (who asked it)
      stop_record(p, now);
    }
    if (over) verdict(r, now);
    if (r.state == tricks::PlayState::Done)
      end_trick(r.reason, r.guard != nullptr ? r.guard : "", r.elapsed_ms, r.expected_ticks, now);
    else if (r.state == tricks::PlayState::Failed)
      end_trick(r.refused ? KILO_PLAY_END_REFUSED : KILO_PLAY_END_FAILED, r.error != nullptr ? r.error : "?", 0,
                r.expected_ticks, now);
  }
  if (tail_end_us_ != 0 && now >= tail_end_us_) tail_end_us_ = 0;
  for (uint32_t i = 0; i < n_runs_; i++) {  // post-rolls over: fetchable
    Run& x = runs_[(head_ + i) % kMaxRuns];
    if ((x.flags & KILO_WALK_FLAGS_RECORDING) && x.end_us != 0 && now >= x.end_us + kPostRollUs) {
      x.flags &= (uint8_t)~KILO_WALK_FLAGS_RECORDING;
      runs_changed_++;
    }
  }
}

// PLAY_BEGIN: the trick, the move's version, how it plays, who asked, the battery and mode, the builds (a
// trick refused before it was made: its name, play 0).
void Recorder::play_begin(const char* trick, uint32_t run, uint32_t play, uint64_t now, const tricks::Trick* t,
                          uint8_t speed, bool mirror) {
  const BodyState& b = link_.state();
  kilo_rec_play_begin_t h = {};
  h.run = run;
  h.play = play;
  if (t != nullptr) {
    h.tid = tricks::trick_id_for(*t);
    h.frames = t->n_frames;
    h.crc = tricks::trick_crc16(*t);
    h.design = t->design;
  }
  h.speed = speed;
  h.mirror = mirror ? 1 : 0;
  h.by = have_key_ && now - last_key_us_ < kKeyRecentUs ? last_by_ : (uint8_t)KILO_PLAY_BY_OTHER;
  h.mode = b.has_telemetry ? b.telemetry.mode : 0xFF;
  h.battery_mv = b.has_telemetry ? b.telemetry.batt_mv : 0;
  h.mind_build = mind_build_;
  h.body_build = b.has_hello ? b.hello.fw_build : 0;
  typed_at(now, KILO_WALK_RECORD_PLAY_BEGIN, &h, sizeof h, trick);
}

void Recorder::trick_header(const tricks::Trick& t, uint32_t id, uint32_t play, uint8_t speed, bool mirror,
                            uint64_t now) {
  play_begin(t.name, id, play, now, &t, speed, mirror);
  char buf[256];
  size_t n;
  // each keyframe's ticks at 1x, and the loop (two lines: a MARK holds 255 B, a trick up to kMaxFrames)
  n = format(buf, sizeof buf, "frames dur=");
  for (uint8_t i = 0; i < t.n_frames; i++) n += format(buf + n, sizeof buf - n, i ? ",%u" : "%u", (unsigned)t.frames[i].dur);
  mark_line(buf, now);
  n = format(buf, sizeof buf, "frames hold=");
  for (uint8_t i = 0; i < t.n_frames; i++) n += format(buf + n, sizeof buf - n, i ? ",%u" : "%u", (unsigned)t.frames[i].hold);
  format(buf + n, sizeof buf - n, " loop=%u,%u,%u", (unsigned)t.loop_start, (unsigned)t.loop_end, (unsigned)t.repeats);
  mark_line(buf, now);
  // a move the model predicts the path of (engine/rear.h, engine/skill.h): each frame's name and its
  // predicted TELEMETRY nose up (and roll, when it has one) at the frame's end, tenths of a degree
  if (t.track_a16 != nullptr) {
    if (t.frame_names != nullptr) {
      n = format(buf, sizeof buf, "path names=");
      for (uint8_t i = 0; i < t.n_frames; i++) n += format(buf + n, sizeof buf - n, i ? ",%s" : "%s", t.frame_names[i]);
      mark_line(buf, now);
    }
    n = format(buf, sizeof buf, "path predicted=");
    for (uint8_t i = 0; i < t.n_frames; i++)
      n += format(buf + n, sizeof buf - n, i ? ",%d" : "%d", (int)t.track_a16[i] * 10 / 16);
    mark_line(buf, now);
    if (t.track_roll_a16 != nullptr) {
      n = format(buf, sizeof buf, "path roll=");
      for (uint8_t i = 0; i < t.n_frames; i++)
        n += format(buf + n, sizeof buf - n, i ? ",%d" : "%d", (int)(mirror ? -t.track_roll_a16[i] : t.track_roll_a16[i]) * 10 / 16);
      mark_line(buf, now);
    }
    format(buf, sizeof buf, "path band=%d", (int)t.track_band_a16 * 10 / 16);
    mark_line(buf, now);
  }
}

// The model's attitude path the player watches (engine/predict.h), once it plays: per frame the TELEMETRY
// pitch (nose down +) and roll at the frame's end and the band's widening, tenths of a degree, the
// adaptation's band (tricks/model.h kAdaptBandA16), and the moves' knots. `kilo.logs` reads it (trickrec: measured against the model on both axes).
void Recorder::model_marks(const tricks::TrickPlayer& p, uint64_t now) {
  const tricks::PlayResult& r = p.result();
  const tricks::Trick* t = p.trick();
  if (!r.predicted || t == nullptr || !following()) return;
  const engine::Prediction& pr = p.prediction();
  char buf[250];
  const int16_t* rows[3] = {pr.pitch, pr.roll, pr.wide};
  const char* keys[3] = {"pitch", "roll", "wide"};
  for (int k = 0; k < 3; k++) {
    size_t n = format(buf, sizeof buf, "model %s=", keys[k]);
    for (uint8_t i = 0; i < pr.n; i++) n += format(buf + n, sizeof buf - n, i ? ",%d" : "%d", (int)rows[k][i] * 10 / 16);
    if (k == 2) format(buf + n, sizeof buf - n, " band=%d", (int)tricks::kAdaptBandA16 * 10 / 16);
    mark_line(buf, now);
  }
  // the moves' knots (engine/predict.h), only the frames that have one: frame:thousandths of the way:pitch:roll
  // (the line always, empty when none: a recording without it is from before the knots)
  size_t n = format(buf, sizeof buf, "model knot=");
  bool any = false;
  for (uint8_t i = 0; i < pr.n; i++) {
    if (pr.knot_u[i] == 0) continue;
    n += format(buf + n, sizeof buf - n, any ? ",%u:%d:%d:%d" : "%u:%d:%d:%d", (unsigned)i,
                (int)pr.knot_u[i] * 1000 / 255, (int)pr.knot_pitch[i] * 10 / 16, (int)pr.knot_roll[i] * 10 / 16);
    any = true;
  }
  mark_line(buf, now);
}

// A play over (any trick, the alive layer's sitting moves too): the session's counts of what the watch saw.
void Recorder::judge(const tricks::TrickPlayer& p, uint64_t now) {
  (void)now;
  const tricks::PlayResult& r = p.result();
  if (r.play == 0 || r.play == judged_play_ || metrics_ == nullptr) return;
  if (r.state != tricks::PlayState::Done && r.state != tricks::PlayState::Failed) return;
  judged_play_ = r.play;
  const char* name = p.trick() != nullptr ? p.trick()->name : "?";
  if (r.off_balance) metrics_->off_balance.add(name);
  if (r.refused) metrics_->model_refused.add(name);
  if (r.overload) metrics_->overload.add(name);
  for (uint8_t i = 0; i < r.adapted; i++) metrics_->adapted.add(name);
}

void Recorder::begin_trick(const tricks::TrickPlayer& p, uint64_t now) {
  trick_play_ = p.result().play;
  play_marked_ = false;
  stop_marked_ = false;
  const tricks::Trick* t = p.trick();
  Run* r = begin_run(KILO_RUN_KIND_TRICK, now);
  trick_ = r->id;
  if (t == nullptr) return;
  trick_name_ = t->name;
  trick_header(*t, r->id, p.result().play, p.speed(), p.mirrored(), now);
  trick_text(r);
  if (metrics_ != nullptr) {
    metrics_->tricks++;
    metrics_->trick_names.add(t->name);
  }
}

void Recorder::end_trick(uint8_t reason, const char* why, uint32_t elapsed_ms, uint32_t expected, uint64_t now) {
  const BodyState& b = link_.state();
  kilo_rec_play_end_t e = {};
  e.run = trick_;
  e.reason = reason;
  e.mode = b.has_telemetry ? b.telemetry.mode : 0xFF;
  e.battery_mv = b.has_telemetry ? b.telemetry.batt_mv : 0;
  e.elapsed_ms = elapsed_ms;
  e.expected_ticks = expected;
  typed_at(now, KILO_WALK_RECORD_PLAY_END, &e, sizeof e, trick_name_, why);
  if (alive_) {  // a play without a run
    alive_ = false;
    return;
  }
  const char* name = kilo_play_end_name(reason);
  Run* r = run(trick_);
  if (r != nullptr) {
    if (reason == KILO_PLAY_END_DONE) r->flags |= KILO_WALK_FLAGS_ENDED_OK;
    char text[KILO_HOST_WALK_TEXT_MAX + 1];
    format(text, sizeof text, "%s end=%s", r->text, name);
    set_text(r, text);
  }
  if (metrics_ != nullptr) metrics_->trick_ends.add(name);
  end_run(trick_, now);
  trick_ = 0;
}

// The trick run's label: "trick=NAME".
void Recorder::trick_text(Run* r) {
  char text[KILO_HOST_WALK_TEXT_MAX + 1];
  format(text, sizeof text, "trick=%s", trick_name_);
  set_text(r, text);
}

void Recorder::trick_refused(const char* trick, const char* why) {
  if (!attached()) return;
  uint64_t now = clock_.now_us();
  if (following()) end_trick(KILO_PLAY_END_FAILED, "another play began", 0, 0, now);
  Run* r = begin_run(KILO_RUN_KIND_TRICK, now);
  trick_ = r->id;
  trick_name_ = trick;
  play_begin(trick, r->id, 0, now, nullptr, 0, false);  // refused before it was made: its name only
  trick_text(r);
  if (metrics_ != nullptr) {
    metrics_->tricks++;
    metrics_->trick_names.add(trick);
    metrics_->refusals.add(why);
  }
  end_trick(KILO_PLAY_END_REFUSED, why, 0, 0, now);
}

void Recorder::measure_begin(const char* fields) {
  if (!attached()) return;
  uint64_t now = clock_.now_us();
  if (measure_ != 0) measure_end("end reason=ABORTED why=another measurement began", "ABORTED", false);
  Run* r = begin_run(KILO_RUN_KIND_TRICK, now);
  measure_ = r->id;
  const BodyState& b = link_.state();
  char line[250];
  size_t n = format(line, sizeof line, "measure id=%u format=1 mind_build=%08x", (unsigned)r->id, (unsigned)mind_build_);
  if (b.has_hello) n += format(line + n, sizeof line - n, " body_build=%08x", (unsigned)b.hello.fw_build);
  format(line + n, sizeof line - n, " %s", fields);
  mark_line(line, now);
  set_text(r, "measure=self");
  r->flags |= KILO_WALK_FLAGS_STREAMED;
}

void Recorder::measure_end(const char* line, const char* reason, bool ok) {
  if (measure_ == 0) return;
  uint64_t now = clock_.now_us();
  mark_line(line, now);
  Run* r = run(measure_);
  if (r != nullptr) {
    if (ok) r->flags |= KILO_WALK_FLAGS_ENDED_OK;
    char text[KILO_HOST_WALK_TEXT_MAX + 1];
    format(text, sizeof text, "measure=self end=%s", reason);
    set_text(r, text);
  }
  end_run(measure_, now);
  measure_ = 0;
}

void Recorder::key_arrived(uint16_t arg, const char* grid, const char* label) {
  last_key_us_ = clock_.now_us();
  have_key_ = true;
  last_by_ = KILO_PLAY_BY_REMOTE;
  key_outcome(arg, grid, label, KILO_KEY_OUTCOME_ACCEPTED, KILO_KEY_REASON_NONE, "");
}

void Recorder::laptop_asked() {
  last_key_us_ = clock_.now_us();
  have_key_ = true;
  last_by_ = KILO_PLAY_BY_LAPTOP;
}

void Recorder::key_outcome(uint16_t arg, const char* grid, const char* label, uint8_t outcome, uint8_t reason,
                           const char* detail) {
  kilo_rec_key_t k;
  k.arg = arg;
  k.outcome = outcome;
  k.reason = reason;
  typed(KILO_WALK_RECORD_KEY, &k, sizeof k, grid != nullptr ? grid : "?", label != nullptr ? label : "",
        detail != nullptr ? detail : "");
}

void Recorder::request(uint8_t asker, uint8_t what, bool accepted, uint8_t reason, uint8_t check, uint8_t posture,
                       uint32_t id, const char* name, const char* detail) {
  kilo_rec_request_t q;
  q.asker = asker;
  q.what = what;
  q.accepted = accepted ? 1 : 0;
  q.reason = reason;
  q.check = check;
  q.posture = posture;
  q.id = id;
  typed(KILO_WALK_RECORD_REQUEST, &q, sizeof q, name != nullptr ? name : "", detail != nullptr ? detail : "");
}

void Recorder::choice(const char* chosen, const char* reason, uint8_t energy, uint8_t curiosity, uint8_t sociability,
                      uint8_t arousal) {
  kilo_rec_choice_t c;
  c.energy = energy;
  c.curiosity = curiosity;
  c.sociability = sociability;
  c.arousal = arousal;
  typed(KILO_WALK_RECORD_CHOICE, &c, sizeof c, chosen != nullptr ? chosen : "none", reason != nullptr ? reason : "");
}

void Recorder::pi_power(uint8_t event, uint32_t throttled, uint32_t board_up_s, uint32_t mind_up_s) {
  kilo_rec_pi_power_t p;
  p.event = event;
  p.throttled = throttled;
  p.board_up_s = board_up_s;
  p.mind_up_s = mind_up_s;
  typed(KILO_WALK_RECORD_PI_POWER, &p, sizeof p);
}

void Recorder::camera(const kilo_now_camera_t& c) { typed(KILO_WALK_RECORD_CAMERA, &c, sizeof c); }
void Recorder::battery(const kilo_now_battery_t& b) { typed(KILO_WALK_RECORD_BATTERY, &b, sizeof b); }

// ---- records --------------------------------------------------------------------------------

void Recorder::run_mark(uint32_t id, uint8_t kind, uint8_t event, uint64_t now) {
  kilo_run_mark_t m;
  m.id = id;
  m.kind = kind;
  m.event = event;
  flight_.append(KILO_WALK_RECORD_RUN, now, &m, sizeof m);
}

bool Recorder::admit(const ModelNumbers& numbers, uint8_t kind, uint32_t seq, uint32_t unsaved_seq, uint32_t card_pct) {
  if (!flight_.ready()) return false;
  uint32_t way = streams::gives_way(kind);
  if (way == 0) return true;
  const auto& sight = numbers.loops.sight;
  const struct {
    int32_t ram_kb, card_pct;
    uint32_t ring_part;
  } l = way == 1 ? decltype(l){sight.shed_raw_kb, sight.shed_raw_pct, 4} : decltype(l){sight.shed_reduced_kb, sight.shed_reduced_pct, 2};
  Shed& s = shed_[streams::giver(kind)];
  uint32_t from = unsaved_seq > flight_.first_seq() ? unsaved_seq : flight_.first_seq();
  uint32_t waiting = flight_.next_seq() > from ? (flight_.next_seq() - from) * (kBlockBytes >> 10) : 0;  // KB
  uint32_t part = (flight_.capacity() >> 10) / l.ring_part;
  uint8_t why = waiting >= (part < (uint32_t)l.ram_kb ? part : (uint32_t)l.ram_kb) ? KILO_SHED_WHY_RAM
                : card_pct >= (uint32_t)l.card_pct                       ? KILO_SHED_WHY_CARD
                                                               : KILO_SHED_WHY_RECORDED_AGAIN;
  if (why != KILO_SHED_WHY_RECORDED_AGAIN) s.count++;
  uint64_t now = clock_.now_us();
  if (why != s.why || (why != KILO_SHED_WHY_RECORDED_AGAIN && now - s.said_us >= 1000000u)) {
    s.why = why;
    s.said_us = now;
    kilo_rec_shed_t r = {kind, why, seq, s.count};
    typed_at(now, KILO_WALK_RECORD_SHED, &r, sizeof r);
  }
  return why == KILO_SHED_WHY_RECORDED_AGAIN;
}

void Recorder::typed_at(uint64_t now, uint8_t kind, const void* s, uint32_t n, const char* a, const char* b,
                        const char* c) {
  uint8_t buf[255];
  if (n > sizeof buf) return;
  mem_copy(buf, s, n);
  const char* texts[3] = {a, b, c};
  int last = -1;
  for (int i = 0; i < 3; i++)
    if (texts[i] != nullptr) last = i;
  for (int i = 0; i <= last; i++) {  // each ended by a 0, the last by the record's end
    const char* t = texts[i] != nullptr ? texts[i] : "";
    while (*t != '\0' && n < sizeof buf - (i < last ? 1u : 0u)) buf[n++] = (uint8_t)*t++;
    if (i < last && n < sizeof buf) buf[n++] = 0;
  }
  flight_.append(kind, now, buf, n);
}

void Recorder::mark_line(const char* line, uint64_t now) {
  uint32_t n = 0;
  while (line[n] != '\0' && n < 255) n++;
  flight_.append(KILO_WALK_RECORD_MARK, now, line, n);
}

void Recorder::set_text(Run* r, const char* text) {
  if (r == nullptr) return;
  uint32_t n = 0;
  while (text[n] != '\0' && n < KILO_HOST_WALK_TEXT_MAX) n++;
  mem_copy(r->text, text, n);
  if (n < KILO_HOST_WALK_TEXT_MAX) r->text[n] = '\0';
  r->text_len = (uint8_t)n;
  runs_changed_++;
}

void Recorder::write(LogLevel level, const char* line) {
  uint8_t lv = (uint8_t)level;
  uint32_t n = 0;
  while (line[n] != '\0' && n < 254) n++;
  flight_.append(KILO_WALK_RECORD_LOG, clock_.now_us(), &lv, 1, line, n);
}

void Recorder::on_frame(bool tx, uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len, uint64_t now) {
  if (tx && type == KILO_MSG_HEARTBEAT) {
    flight_.count_skipped(now);
    return;
  }
  uint8_t ts[2] = {type, seq};
  flight_.append(tx ? KILO_WALK_RECORD_TX : KILO_WALK_RECORD_RX, now, ts, 2, payload, len);
  if (tx && type == KILO_MSG_POSE && walk_ != 0) {
    Run* r = run(walk_);
    if (r != nullptr) r->feet++;
  }
}

// ---- walks ----------------------------------------------------------------------------------

void Recorder::walk_text(const engine::Walker& w, const char* end) {
  Run* r = run(walk_);
  if (r == nullptr) return;
  const engine::WalkGoal& g = w.goal();
  real speed = (r->flags & KILO_WALK_FLAGS_STREAMED) ? w.solver().timing().speed_mm_s : g.speed_mm_s;
  // "gait=trot dir=forward speed=55.6[ end=REASON]" (Line puts a space before each key)
  Line s("");
  s.str("gait", g.gait->name);
  s.str("dir", engine::direction_name(g.direction));
  if (speed >= 0) s.fixed("speed", speed, 1);
  else s.str("speed", "default");
  if (end != nullptr) s.str("end", end);
  set_text(r, s.text() + 1);  // without the leading space
}

void Recorder::goal_line(const char* word, const engine::WalkGoal& g, uint64_t now) {
  Line l(word);
  l.str("pattern", g.gait->name);
  l.str("dir", engine::direction_name(g.direction));
  if (g.steer != 0) l.fixed("steer", g.steer, 2);  // the remote's A6 / C6 while walking (+ left)
  if (g.speed_mm_s >= 0) l.fixed("speed_asked", g.speed_mm_s, 1);
  else l.str("speed_asked", "default");
  l.unum("balance", g.balance ? 1u : 0u);
  mark_line(l.text(), now);
}

void Recorder::timing_line(const char* word, const engine::Walker& w, uint64_t now) {
  const engine::Solver& p = w.solver();
  engine::Timing tm = p.timing();
  Line l(word);
  l.unum("tick", (unsigned)p.tick());
  l.str("pattern", p.gait().name);
  l.str("dir", engine::direction_name(p.direction()));
  if (p.steer() != 0) l.fixed("steer", p.steer(), 2);
  l.fixed("speed", tm.speed_mm_s, 1);
  l.fixed("speed_set", p.speed_mm_s(), 1);
  l.fixed("stride_mm", tm.stride_mm, 1);
  l.fixed("period_ms", tm.period_ms, 1);
  l.fixed("stance_ms", tm.stance_ticks * (real)KILO_TICK_MS, 1);
  l.num("swing_ticks", tm.swing_ticks);
  l.fixed("cadence", tm.cadence, 2);
  if (p.changing()) l.str("pending", p.pending_gait()->name);
  if (p.stopping()) l.unum("stopping", 1);
  mark_line(l.text(), now);
}

// The walk's odometry so far (engine::Odometer): the feet's push, the model's ground fraction, the
// estimate of how far he went and where, at the solver's tick.
void Recorder::odometry_line(const engine::Walker& w, uint64_t now) {
  const engine::Odometer& o = w.odometry();
  const engine::Solver& p = w.solver();
  int gi = 0;
  for (int i = 0; i < engine::kGaits; i++)
    if (&engine::kGaitTable[i] == &p.gait()) gi = i;
  Line l("odometry");
  l.unum("tick", (unsigned)p.tick());
  l.unum("ticks", o.ticks());
  l.fixed("pushed_mm", o.pushed_mm(), 1);
  l.fixed("ground_frac", p.model().ground_frac[gi], 3);
  l.fixed("travel_mm", o.travel_mm(), 1);
  l.fixed("x_mm", o.x_mm(), 1);
  l.fixed("y_mm", o.y_mm(), 1);
  mark_line(l.text(), now);
}

void Recorder::on_walk_mark(const engine::Walker& w, engine::WalkMark mark) {
  if (!attached()) return;
  uint64_t now = clock_.now_us();
  using engine::WalkMark;
  if (mark == WalkMark::Setup) {
    if (walk_ != 0) end_run(walk_, now);  // cannot be: a walk ends before the next one's setup
    Run* r = begin_run(KILO_RUN_KIND_WALK, now);
    walk_ = r->id;
    last_ = {};
    const BodyState& b = link_.state();
    Line l("walk");
    l.unum("id", (unsigned)r->id);
    l.unum("format", KILO_HOST_WALK_FORMAT);
    // t0 on the mind's clock, in two 32-bit halves of microseconds (fmt has no 64-bit conversion)
    l.unum("t0_us_hi", (unsigned)(now >> 32));
    l.unum("t0_us_lo", (unsigned)(now & 0xFFFFFFFFu));
    l.unum("setup_us", 0);
    l.hex("mind_build", (unsigned)mind_build_);
    if (b.has_hello) {
      l.hex("body_build", (unsigned)b.hello.fw_build);
      l.unum("proto", (unsigned)b.hello.proto_major * 100u + b.hello.proto_minor);
    }
    l.num("epoch", b.epoch);
    l.unum("tick_ms", KILO_TICK_MS);
    if (b.has_telemetry) l.unum("battery_mv", b.telemetry.batt_mv);
    mark_line(l.text(), now);
    goal_line("setup", w.goal(), now);
    walk_text(w, nullptr);
    if (metrics_ != nullptr) metrics_->walks++;
    return;
  }
  if (walk_ == 0) return;
  Run* r = run(walk_);
  switch (mark) {
    case WalkMark::Setup:
      break;
    case WalkMark::Stream: {
      if (r != nullptr) r->flags |= KILO_WALK_FLAGS_STREAMED;
      timing_line("stream", w, now);
      const engine::SolverConfig& c = w.solver().config();
      const engine::Gait& gt = w.solver().gait();
      Line l("config");
      l.fixed("margin_mm", gt.margin_mm, 1);
      l.fixed("roll_max_deg", gt.roll_max_deg, 1);
      l.fixed("roll_cost", gt.roll_cost, 1);
      l.fixed("dx_max_mm", c.dx_max_mm, 1);
      l.fixed("dx_step_mm", c.dx_step_mm, 2);
      l.fixed("roll_step_deg", c.roll_step_deg, 2);
      l.fixed("smooth", c.smooth, 1);
      l.fixed("smooth2", c.smooth2, 1);
      l.fixed("lean_tol_mm", c.lean_tol_mm, 2);
      l.fixed("gate_deg", c.gate_deg, 1);
      l.num("hold_max", c.hold_max);
      l.fixed("catch_deg", c.catch_deg, 1);
      l.unum("lean", c.lean ? 1u : 0u);
      mark_line(l.text(), now);
      const planner::BodyModel& m = w.solver().model();
      Line g("model");
      g.fixed("l1_mm", m.l1_mm, 1);
      g.fixed("l2_mm", m.l2_mm, 1);
      g.fixed("foot_r_mm", m.foot_r_mm, 1);
      g.fixed("length_mm", m.length_mm, 1);
      g.fixed("track_mm", m.track_mm, 1);
      g.fixed("servo_lag_ms", m.servo_lag_ms, 1);
      g.fixed("servo_tau_ms", m.servo_tau_ms, 1);
      g.fixed("slew_deg_per_tick", m.slew_deg_per_tick, 1);
      g.fixed("reach_frac", m.reach_frac, 3);
      g.fixed("knee_max_deg", m.knee_max_deg, 1);
      g.fixed("total_g", m.total_g(), 1);
      mark_line(g.text(), now);
      // the lumped masses: grams at x, y, z (mm, body frame)
      Line ms("masses");
      const planner::Mass* mass[3] = {&m.body, &m.battery, &m.pi};
      const char* names[3][4] = {{"body_g", "body_x", "body_y", "body_z"},
                                 {"battery_g", "battery_x", "battery_y", "battery_z"},
                                 {"pi_g", "pi_x", "pi_y", "pi_z"}};
      for (int i = 0; i < 3; i++) {
        ms.fixed(names[i][0], mass[i]->grams, 1);
        ms.fixed(names[i][1], mass[i]->x, 1);
        ms.fixed(names[i][2], mass[i]->y, 1);
        ms.fixed(names[i][3], mass[i]->z, 1);
      }
      ms.fixed("upper_leg_g", m.upper_leg_g, 1);
      ms.fixed("upper_leg_at", m.upper_leg_at, 2);
      ms.fixed("lower_leg_g", m.lower_leg_g, 1);
      ms.fixed("lower_leg_at", m.lower_leg_at, 2);
      mark_line(ms.text(), now);
      walk_text(w, nullptr);
      break;
    }
    case WalkMark::Change:
      goal_line("change", w.goal(), now);
      if (w.phase() == engine::WalkPhase::Streaming) {
        odometry_line(w, now);  // so far, at the speed before the change
        timing_line("timing", w, now);
      }
      walk_text(w, nullptr);
      break;
    case WalkMark::Stop: {
      Line l("stop");
      l.unum("tick", (unsigned)w.solver().tick());
      if (w.solver().halting()) {  // the quick stop: from this tick on, the ticks before it planned again
        l.unum("quick", 1);
        l.unum("replanned", w.replanned());
      }
      mark_line(l.text(), now);
      break;
    }
    case WalkMark::Queued:
      goal_line("queued", w.queued_goal(), now);
      break;
    case WalkMark::End: {
      bool streamed = r != nullptr && (r->flags & KILO_WALK_FLAGS_STREAMED);
      const char* why = w.ended() != nullptr ? w.ended() : "?";
      const engine::StreamStats& s = w.stream_stats();
      const engine::SolverStats& ps = w.solver().stats();
      Line res("result");
      res.unum("sent", s.sent);
      res.unum("skipped", s.skipped);
      res.unum("underruns", s.underruns);
      res.unum("max_behind", s.max_behind);
      res.unum("dropped_rx", s.dropped_rx);
      if (streamed) {
        res.unum("holds", ps.holds);
        res.unum("catches", ps.catches);
        res.unum("waits", ps.waits);
        res.fixed("min_margin_mm", ps.min_margin, 1);
        res.unum("tick", (unsigned)w.solver().tick());
      }
      res.unum("clock_resets", w.body_clock().resets());
      mark_line(res.text(), now);
      planner::ErrorEstimate est;
      if (streamed && w.tracker().estimate(&est)) {
        Line x("error");
        x.unum("samples", est.samples);
        x.fixed("offset_pitch_deg", est.offset_pitch_deg, 2);
        x.fixed("offset_roll_deg", est.offset_roll_deg, 2);
        if (est.has_lag) {
          x.fixed("lag_ms", est.lag_ms, 1);
          x.fixed("lag_quality", est.lag_quality, 2);
        }
        x.fixed("spike_deg", est.spike_deg, 2);
        x.fixed("corr_pitch_deg", est.corr_pitch_deg, 2);
        x.fixed("corr_roll_deg", est.corr_roll_deg, 2);
        mark_line(x.text(), now);
      }
      if (streamed) {  // the heading hold (engine/heading.h): what it learned, how far he turned
        const engine::HeadingHold& h = w.heading();
        Line x("heading");
        x.str("gait", w.solver().gait().name);
        x.str("motion", h.motion() == engine::Motion::Turn ? "turning" : "straight");
        x.fixed("turned_deg", h.heading(), 1);
        x.fixed("held_s", h.held_s(), 1);
        real rate, plan;
        if (h.settled_rate(&rate, &plan)) {
          x.fixed("settled_dps", rate, 2);
          x.fixed("plan_dps", plan, 2);
        }
        x.fixed("trim", h.trim(), 3);
        x.fixed("own_dps", h.learned(), 2);
        x.fixed("gyro_offset_dps", w.gyro_bias().bias(), 3);
        x.unum("offset_known", w.gyro_bias().known() ? 1u : 0u);
        x.unum("at_bound", h.at_bound() ? 1u : 0u);
        mark_line(x.text(), now);
      }
      if (streamed) odometry_line(w, now);
      Line l("end");
      l.unum("ok", w.ended_ok() ? 1u : 0u);
      l.unum("streamed", streamed ? 1u : 0u);
      l.str("reason", why);  // last: it may hold spaces
      mark_line(l.text(), now);
      if (r != nullptr && w.ended_ok()) r->flags |= KILO_WALK_FLAGS_ENDED_OK;
      walk_text(w, why);
      if (metrics_ != nullptr) {
        if (w.ended_ok()) metrics_->walks_ok++;
        metrics_->walk_ends.add(why);
        if (streamed) {
          metrics_->walk_holds += ps.holds;
          metrics_->walk_catches += ps.catches;
        }
      }
      end_run(walk_, now);
      walk_ = 0;
      break;
    }
  }
}

void Recorder::on_walk_tick(const engine::Walker& w, const engine::TickPlan& tp, bool sent) {
  if (walk_ == 0) return;
  uint64_t now = clock_.now_us();
  kilo_walk_plan_t p;
  p.tick = tp.tick;
  p.sent = sent ? 1 : 0;
  p.lifting = tp.lifting;
  p.support = tp.support;
  p.margin = mm10(tp.margin);
  p.plan_pitch = a16(tp.plan_pitch);
  p.plan_roll = a16(tp.plan_roll);
  p.pitch = a16(tp.pitch);
  p.roll = a16(tp.roll);
  flight_.append(KILO_WALK_RECORD_PLAN, now, &p, sizeof p);
  const engine::SolverStats& s = w.solver().stats();
  if (s.holds != last_.holds || s.catches != last_.catches || s.waits != last_.waits) {
    kilo_walk_planner_t q;
    q.tick = tp.tick;
    q.holds = s.holds;
    q.catches = s.catches;
    q.waits = s.waits;
    q.min_margin = mm10(s.min_margin);
    flight_.append(KILO_WALK_RECORD_PLANNER, now, &q, sizeof q);
    last_ = s;
  }
}

}  // namespace record
}  // namespace kilo
