#include "record/recorder.h"
#include "engine/move_records.h"
#include "engine/walk_records.h"
#include "link/names.h"
#include "proto/kilo_names.h"
#include "util/fmt.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {
namespace record {

namespace {

using planner::real;

// A run's label, "word key=value key=value ...", built a field at a time.
class Line {
 public:
  explicit Line(const char* word) __attribute__((noinline));
  void str(const char* key, const char* v) __attribute__((noinline));
  // A real with this many decimals (1..3); "nan", "inf", "-inf" past +-2e6.
  void fixed(const char* key, real v, int decimals) __attribute__((noinline));
  const char* text() const { return buf_; }

 private:
  char buf_[250];
  size_t n_;
};

Line::Line(const char* word) { n_ = format(buf_, sizeof buf_, "%s", word); }
void Line::str(const char* key, const char* v) { n_ += format(buf_ + n_, sizeof buf_ - n_, " %s=%s", key, v); }

void Line::fixed(const char* key, real v, int decimals) {
  if (v != v) return str(key, "nan");
  if (v > (real)2e6 || v < (real)-2e6) return str(key, v > 0 ? "inf" : "-inf");
  n_ += format(buf_ + n_, sizeof buf_ - n_, " %s=", key);
  n_ += format_fixed(buf_ + n_, sizeof buf_ - n_, planner::fixed_i(v, decimals), decimals);  // |n| < 2e9
}

// A number in a record's unit, `per` of them to one; none, or off the scale: -32768 (un: 65535).
int16_t in(real v, real per) {
  v *= per;
  return v != v || v > (real)32767 || v < (real)-32767 ? (int16_t)-32768 : (int16_t)planner::round_i(v);
}
uint16_t un(real v, real per) {
  v *= per;
  return v != v || v > (real)65534 || v < 0 ? (uint16_t)65535 : (uint16_t)planner::round_i(v);
}
int16_t mm10(real mm) { return in(mm, 10); }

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

void Recorder::attach(uint8_t* storage, uint32_t bytes, uint32_t mind_build, uint64_t start_us) {
  mind_build_ = mind_build;
  const kilo_rec_start_t s = {(uint32_t)start_us, (uint32_t)(start_us >> 32), KILO_HOST_WALK_FORMAT, KILO_BODY, KILO_BOARD_SPEC};
  flight_.attach(storage, bytes, &s);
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

// What the mind concludes of a play that is over (VERDICT): how far off the model he got at most and at which
// reading, whether the watch stopped it, or the check that refused it, and what the recorded plays say of it; the servo load the model gives
// it (the seconds past hold_kgcm), which servo (canonical id, as played), in the move into which frame, and its
// least margin; how far the play got (the furthest frame begun before a stop). kilo.logs.learn reads them: the
// servos' strength against the pack's voltage, the margin that separates the plays that held from those that fell;
// kilo.logs.battery counts the dip of a play stopped past the load's frame.
void Recorder::verdict(const tricks::PlayResult& r, uint64_t now) {
  if (!r.worst.any && r.check.refused == KILO_MOVE_CHECK_NONE && r.check.limit.says == KILO_LIMIT_SAYS_NONE) return;
  kilo_rec_verdict_t v = {};
  v.run = trick_;
  v.off_balance = r.off_balance ? 1 : 0;
  v.refused = r.check.refused;
  v.reached = r.reached;
  if (r.worst.any) {
    v.has_worst = 1;
    v.worst_axis = r.worst.axis;
    v.worst_frame = r.worst.frame;
    v.worst = r.worst.off;
    v.worst_tick = r.worst.tick;
    v.worst_at_ms = r.worst.us / 1000u;
  }
  v.adapted = r.adapted;
  if (r.load_kgcm > 0) {
    v.loaded = 1;
    v.load = (uint16_t)(r.load_kgcm * 100 + 0.5f);
    v.over = (uint16_t)(r.over_s * 100 + 0.5f);
    v.load_joint = (int8_t)r.load_joint;
    v.load_frame = r.load_frame;
    v.margin = (int16_t)planner::round_i(r.margin_mm * 10);
  }
  v.limit = r.check.limit.says;
  v.limit_group = r.check.limit.group;
  v.limit_held = r.check.limit.held;
  v.limit_gave = r.check.limit.gave;
  v.limit_level = (uint16_t)(r.check.limit.kgcm * 100 + 0.5f);
  v.limit_asks = (uint16_t)(r.check.limit.asks_s * 100 + 0.5f);
  typed_at(now, KILO_WALK_RECORD_VERDICT, &v, sizeof v, trick_name_);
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

// What the model said of the play before it played, and what the check made of it (engine/move_records.h).
void Recorder::foreseen(const tricks::TrickPlayer& p, const tricks::PlayResult& r, uint64_t now) {
  if (r.check.done && checked_ != r.play) {
    checked_ = r.play;
    const kilo_rec_foresee_t ask = engine::foresee_record(trick_, p.foresee(), p.speed(), p.foreseen().slices() == 0);
    typed_at(now, KILO_WALK_RECORD_FORESEE, &ask, sizeof ask, trick_name_);
    const kilo_rec_foreseen_t says = engine::foreseen_record(trick_, p.foreseen());
    typed_at(now, KILO_WALK_RECORD_FORESEEN, &says, sizeof says);
    const kilo_rec_check_t c = engine::check_record(trick_, r.check);
    typed_at(now, KILO_WALK_RECORD_CHECK, &c, sizeof c, "");
  }
  if (p.stops().done && stops_ != r.play && checked_ == r.play) {
    stops_ = r.play;
    const kilo_rec_stop_ways_t s = engine::stop_ways_record(trick_, p.stops());
    typed_at(now, KILO_WALK_RECORD_STOP_WAYS, &s, sizeof s);
  }
}

void Recorder::foreseen(const char* name, const kilo_rec_foresee_t& asked, const kilo_rec_foreseen_t& says, const kilo_rec_check_t& check) {
  const uint64_t now = clock_.now_us();
  typed_at(now, KILO_WALK_RECORD_FORESEE, &asked, sizeof asked, name);
  typed_at(now, KILO_WALK_RECORD_FORESEEN, &says, sizeof says);
  typed_at(now, KILO_WALK_RECORD_CHECK, &check, sizeof check, "");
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
        end_trick(q.check.refused ? KILO_PLAY_END_REFUSED : KILO_PLAY_END_FAILED, q.error != nullptr ? q.error : "?", 0,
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
  if (following()) foreseen(p, r, now);
  judge(p, now);
  if (following()) {
    bool acked = p.playing() || (r.state == tricks::PlayState::Done);
    if (acked && !play_marked_) {
      play_marked_ = true;
      Run* run_ = run(trick_);
      // (the play may have begun in the pass that opened the run: never before the run's start)
      uint64_t at = p.played_at_us() != 0 ? p.played_at_us() : now;
      if (run_ != nullptr && at < run_->start_us) at = run_->start_us;
      const tricks::Trick* t = p.trick();
      kilo_rec_play_start_t s = {trick_, (uint16_t)p.base_tick(), p.speed(), 0, 0, 0};
      if (t != nullptr) s.loop_start = t->loop_start, s.loop_end = t->loop_end, s.repeats = t->repeats;
      typed_at(at, KILO_WALK_RECORD_PLAY_START, &s, sizeof s);
      for (uint8_t i = 0; i < r.fast.n; i++) {
        const kilo_rec_too_fast_t f = {trick_, r.fast.at[i].frame, (uint8_t)(r.fast.at[i].roll ? 1 : 0), r.fast.at[i].rate, r.fast.follows};
        typed_at(at, KILO_WALK_RECORD_TOO_FAST, &f, sizeof f, trick_name_);
      }
      if (run_ != nullptr) run_->flags |= KILO_WALK_FLAGS_STREAMED;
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
      end_trick(r.check.refused ? KILO_PLAY_END_REFUSED : KILO_PLAY_END_FAILED, r.error != nullptr ? r.error : "?", 0,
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
  for (uint8_t i = 0; i < t.n_frames; i++) {
    const kilo_rec_play_frame_t f = {id, i, t.frames[i].dur, t.frames[i].hold};
    typed_at(now, KILO_WALK_RECORD_PLAY_FRAME, &f, sizeof f, t.frame_names != nullptr ? t.frame_names[i] : "");
  }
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
  if (r.check.refused) metrics_->model_refused.add(name);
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

void Recorder::measure_begin(kilo_rec_measure_begin_t m) {
  if (!attached()) return;
  uint64_t now = clock_.now_us();
  if (measure_ != 0) {
    kilo_rec_measure_end_t e = {};
    e.reason = KILO_MEASURE_END_REPLACED;
    measure_end(e, "another measurement began");
  }
  Run* r = begin_run(KILO_RUN_KIND_TRICK, now);
  measure_ = r->id;
  const BodyState& b = link_.state();
  m.run = measure_;
  m.mind_build = mind_build_;
  m.body_build = b.has_hello ? b.hello.fw_build : 0;
  typed_at(now, KILO_WALK_RECORD_MEASURE_BEGIN, &m, sizeof m);
  set_text(r, "measure=self");
  r->flags |= KILO_WALK_FLAGS_STREAMED;
}

void Recorder::measure_step(kilo_rec_measure_step_t s, const char* experiment, const char* phase) {
  s.run = measure_;
  typed(KILO_WALK_RECORD_MEASURE_STEP, &s, sizeof s, experiment, phase);
}

void Recorder::measure_base(kilo_rec_measure_base_t b, const char* experiment) {
  b.run = measure_;
  typed(KILO_WALK_RECORD_MEASURE_BASE, &b, sizeof b, experiment);
}

void Recorder::measure_tip(kilo_rec_measure_tip_t t, const char* experiment, const char* phase, const char* how) {
  t.run = measure_;
  typed(KILO_WALK_RECORD_MEASURE_TIP, &t, sizeof t, experiment, phase, how);
}

void Recorder::measure_end(kilo_rec_measure_end_t e, const char* why) {
  uint64_t now = clock_.now_us();
  e.run = measure_;
  typed_at(now, KILO_WALK_RECORD_MEASURE_END, &e, sizeof e, why);
  if (measure_ == 0) return;  // (it ended before its stream began)
  Run* r = run(measure_);
  if (r != nullptr) {
    if (e.reason == KILO_MEASURE_END_DONE) r->flags |= KILO_WALK_FLAGS_ENDED_OK;
    char text[KILO_HOST_WALK_TEXT_MAX + 1];
    format(text, sizeof text, "measure=self end=%s", kilo_measure_end_name(e.reason));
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
void Recorder::battery(const kilo_rec_pack_state_t& b) { typed(KILO_WALK_RECORD_PACK_STATE, &b, sizeof b); }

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
  struct Limit {
    int32_t ram_kb, card_pct;
    uint32_t ring_part;  // eighths
  };
  Limit l = way == 1   ? Limit{sight.shed_raw_kb, sight.shed_raw_pct, 2}
            : way == 2 ? Limit{sight.shed_half_kb, sight.shed_half_pct, 3}
                       : Limit{sight.shed_reduced_kb, sight.shed_reduced_pct, 4};
  Shed& s = shed_[streams::giver(kind)];
  uint32_t from = unsaved_seq > flight_.first_seq() ? unsaved_seq : flight_.first_seq();
  uint32_t waiting = flight_.next_seq() > from ? (flight_.next_seq() - from) * (kBlockBytes >> 10) : 0;  // KB
  if (!session_ && waiting < (uint32_t)sight.shed_raw_kb) roomy_ = false;
  if (roomy_ && way != 1) l.ram_kb = sight.session_kb, l.ring_part = 4;
  uint32_t part = (flight_.capacity() >> 10) / 8 * l.ring_part;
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

// In maintenance or asleep: whether a frame is kept. What changes is, and so is every frame for quiet_after_s after
// it; of the board's streams otherwise one of each kind in quiet_every_s.
bool Recorder::keeps(bool tx, uint8_t type, const uint8_t* payload, uint8_t len, uint64_t now) {
  const auto& n = kSpec.loops.record;
  bool changed = false;
  if (tx) {
    // a frame to the board that is not the last of its kind again (the same one sent again holds what it asked)
    Sent& s = sent_[type % kSentKinds];
    const uint32_t held = len < sizeof s.payload ? len : (uint32_t)sizeof s.payload;
    changed = s.type != type || s.len != len;
    for (uint32_t i = 0; i < held && !changed; i++) changed = s.payload[i] != payload[i];
    s.type = type, s.len = len;
    mem_copy(s.payload, payload, held);
  } else if (!streams::rx_streams(type)) {
    changed = true;  // an event, an answer
  } else if (type == KILO_MSG_TELEMETRY && len >= sizeof(kilo_telemetry_t)) {
    kilo_telemetry_t t;
    mem_copy(&t, payload, sizeof t);
    const uint16_t flags = (uint16_t)(t.flags & ~KILO_TELEMETRY_FLAGS_DIST_FRESH);
    changed = !was_.any || t.mode != was_.mode || t.owners != was_.owners || flags != was_.flags || t.limited != was_.limited || t.support != was_.support || t.epoch != was_.epoch;
    was_ = {true, t.mode, t.owners, flags, t.limited, t.support, t.epoch};
  }
  if (changed) stirred_us_ = now;
  if (tx || now - stirred_us_ < (uint64_t)(n.quiet_after_s * 1e6)) return true;
  uint64_t& kept = kept_us_[type % kRxKinds];
  if (kept != 0 && now - kept < (uint64_t)(n.quiet_every_s * 1e6)) return false;
  kept = now;
  return true;
}

void Recorder::on_frame(bool tx, uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len, uint64_t now) {
  if (tx && type == KILO_MSG_HEARTBEAT) {
    flight_.count_skipped(now);
    return;
  }
  if (quiet_ && !keeps(tx, type, payload, len, now)) {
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

void Recorder::goal(uint8_t step, const engine::WalkGoal& g, uint64_t now) {
  kilo_rec_walk_goal_t r = {};
  r.run = walk_;
  r.step = step;
  r.direction = (uint8_t)g.direction;
  r.balance = 1;  // it is on in every walk; only older recordings have some without
  r.speed_asked = g.speed_mm_s >= 0 ? in(g.speed_mm_s, 10) : (int16_t)-1;
  r.steer = in(g.steer, 100);
  typed_at(now, KILO_WALK_RECORD_WALK_GOAL, &r, sizeof r, g.gait->name);
}

void Recorder::timing(bool begins, const engine::Walker& w, uint64_t now) {
  const engine::Solver& p = w.solver();
  const engine::Timing tm = p.timing();
  kilo_rec_walk_timing_t r = {};
  r.run = walk_;
  r.tick = (uint32_t)p.tick();
  r.begins = begins ? 1 : 0;
  r.stopping = p.stopping() ? 1 : 0;
  r.direction = (uint8_t)p.direction();
  r.swing_ticks = (uint8_t)tm.swing_ticks;
  r.steer = in(p.steer(), 100);
  r.speed = in(tm.speed_mm_s, 10);
  r.speed_set = in(p.speed_mm_s(), 10);
  r.stride = in(tm.stride_mm, 10);
  r.period = un(tm.period_ms, 10);
  r.stance = un(tm.stance_ticks * (real)KILO_TICK_MS, 10);
  r.cadence = un(tm.cadence, 100);
  typed_at(now, KILO_WALK_RECORD_WALK_TIMING, &r, sizeof r, p.gait().name, p.changing() ? p.pending_gait()->name : "");
}

// The walk's odometry so far (engine::Odometer): the feet's push, the model's ground fraction, the
// estimate of how far he went and where, at the solver's tick.
void Recorder::odometry(const engine::Walker& w, uint64_t now) {
  const engine::Odometer& o = w.odometry();
  const engine::Solver& p = w.solver();
  kilo_rec_walk_odometry_t r = {};
  r.run = walk_;
  r.tick = (uint32_t)p.tick();
  r.ticks = o.ticks();
  r.pushed = planner::round_i(o.pushed_mm() * 10);
  r.ground_frac = un(p.model().ground_frac[engine::gait_index(p.gait())], 1000);
  r.travel = planner::round_i(o.travel_mm() * 10);
  r.x = planner::round_i(o.x_mm() * 10);
  r.y = planner::round_i(o.y_mm() * 10);
  typed_at(now, KILO_WALK_RECORD_WALK_ODOMETRY, &r, sizeof r);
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
    const planner::BodyModel& m = w.solver().model();
    kilo_rec_walk_begin_t h = {};
    h.run = walk_;
    h.epoch = (int16_t)b.epoch;
    h.battery_mv = b.has_telemetry ? b.telemetry.batt_mv : 0;
    h.mind_build = mind_build_;
    if (b.has_hello) h.body_build = b.hello.fw_build, h.proto = (uint16_t)(b.hello.proto_major * 100u + b.hello.proto_minor);
    h.servo_lag = un(m.servo_lag_ms, 10);
    h.servo_tau = un(m.servo_tau_ms, 10);
    typed_at(now, KILO_WALK_RECORD_WALK_BEGIN, &h, sizeof h);
    goal(KILO_WALK_GOAL_STEP_SETUP, w.goal(), now);
    walk_text(w, nullptr);
    if (metrics_ != nullptr) metrics_->walks++;
    return;
  }
  if (walk_ == 0) return;
  Run* r = run(walk_);
  switch (mark) {
    case WalkMark::Setup:
      break;
    case WalkMark::Stream:
      if (r != nullptr) r->flags |= KILO_WALK_FLAGS_STREAMED;
      timing(true, w, now);
      walk_text(w, nullptr);
      break;
    case WalkMark::Change:
      goal(KILO_WALK_GOAL_STEP_CHANGE, w.goal(), now);
      if (w.phase() == engine::WalkPhase::Streaming) {
        odometry(w, now);  // so far, at the speed before the change
        timing(false, w, now);
      }
      walk_text(w, nullptr);
      break;
    case WalkMark::Stop: {
      const bool quick = w.solver().halting();  // the quick stop: from this tick on, the ticks before it planned again
      const kilo_rec_walk_stop_t x = {walk_, (uint32_t)w.solver().tick(), (uint8_t)(quick ? 1 : 0), quick ? w.replanned() : 0};
      typed_at(now, KILO_WALK_RECORD_WALK_STOP, &x, sizeof x);
      break;
    }
    case WalkMark::Queued:
      goal(KILO_WALK_GOAL_STEP_QUEUED, w.queued_goal(), now);
      break;
    case WalkMark::End: {
      bool streamed = r != nullptr && (r->flags & KILO_WALK_FLAGS_STREAMED);
      const char* why = w.ended() != nullptr ? w.ended() : "?";
      const engine::StreamStats& s = w.stream_stats();
      const engine::SolverStats& ps = w.solver().stats();
      if (streamed) {  // the heading hold (engine/heading.h): what it learned, how far he turned
        const engine::HeadingHold& h = w.heading();
        kilo_rec_walk_heading_t x = {};
        x.run = walk_;
        x.turning = h.motion() == engine::Motion::Turn ? 1 : 0;
        x.turned = planner::round_i(h.heading() * 10);
        x.held = (uint32_t)planner::round_i(h.held_s() * 10);
        real rate, plan;
        if (h.settled_rate(&rate, &plan)) x.settled = 1, x.settled_rate = in(rate, 100), x.plan_rate = in(plan, 100);
        x.trim = in(h.trim(), 1000);
        x.own_rate = in(h.learned(), 100);
        x.gyro_offset = in(w.gyro_bias().bias(), 1000);
        x.offset_known = w.gyro_bias().known() ? 1 : 0;
        x.at_bound = h.at_bound() ? 1 : 0;
        typed_at(now, KILO_WALK_RECORD_WALK_HEADING, &x, sizeof x, w.solver().gait().name);
        odometry(w, now);
      }
      kilo_rec_walk_end_t e = {};
      e.run = walk_;
      e.ok = w.ended_ok() ? 1 : 0;
      e.streamed = streamed ? 1 : 0;
      e.sent = s.sent, e.skipped = s.skipped, e.underruns = s.underruns, e.max_behind = s.max_behind, e.dropped_rx = s.dropped_rx;
      if (streamed) {
        e.tick = (uint32_t)w.solver().tick();
        e.holds = ps.holds, e.catches = ps.catches, e.waits = ps.waits, e.min_margin = in(ps.min_margin, 10);
      }
      e.clock_resets = w.clock_resets();
      typed_at(now, KILO_WALK_RECORD_WALK_END, &e, sizeof e, why);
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
  const kilo_rec_sway_t sway = engine::sway_record(w.sway());
  typed_at(now, KILO_WALK_RECORD_SWAY, &sway, sizeof sway);
  const kilo_walk_plan_t p = engine::plan_record(tp, sent);
  flight_.append(KILO_WALK_RECORD_PLAN, now, &p, sizeof p);
  const engine::SolverStats& s = w.solver().stats();
  if (s.holds != last_.holds || s.catches != last_.catches || s.waits != last_.waits || s.at_bound != last_.at_bound) {
    kilo_walk_planner_t q;
    q.tick = tp.tick;
    q.holds = s.holds;
    q.catches = s.catches;
    q.waits = s.waits;
    q.min_margin = mm10(s.min_margin);
    q.at_bound = s.at_bound;
    flight_.append(KILO_WALK_RECORD_PLANNER, now, &q, sizeof q);
    last_ = s;
  }
}

}  // namespace record
}  // namespace kilo
