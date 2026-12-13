#include "mind.h"
#include "behaviour/library.h"
#include "link/names.h"
#include "remote/client.h"
#include "remote/keys.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {

namespace {

constexpr uint32_t kBodyLostUs = KILO_BODY_LOST_MS * 1000u;
// How long each move the behaviours start keeps the IMU detectors quiet
constexpr double kPostureMoveS = 0.5;
constexpr double kLookMoveS = 0.3;
constexpr double kTrickMoveS = 2.0;

const behaviour::Personality& personality(const MindConfig& c) {
  return c.personality != nullptr ? *c.personality : behaviour::kPersonality;
}

}  // namespace

Mind::Mind(Serial& serial, Clock& clock, Log& platform_log, Listener* listener, const MindConfig& cfg)
    : clock_(clock),
      cfg_(cfg),
      log_(clock, &platform_log),
      link_(serial, clock, log_),
      listener_(listener),
      host_(listener != nullptr ? *listener : no_listener_, link_, clock, log_, log_, cfg.mind_build),
      walker_(link_, clock, log_),
      player_(link_, clock, log_),
      maker_(player_, &log_),
      maker_battery_(*this),
      body_(*this),
      runner_(body_, personality(cfg), log_, cfg.seed),
      runner_hook_(*this),
      remote_(link_, walker_, player_, maker_, clock, log_),
      measure_(link_, clock, log_),
      measure_hook_(*this),
      intent_(link_, clock, log_, player_, walker_, estimator_),
      posture_hook_(*this),
      host_posture_hook_(*this),
      righting_hook_(*this),
      sleep_(link_, walker_, clock, log_),
      guard_(link_, walker_, clock, log_),
      alive_(link_, player_, maker_, log_, cfg.seed, personality(cfg)),
      sound_(clock, log_, cfg.seed),
      chatter_(cfg.seed),
      eye_driver_(link_),
      recorder_(clock, link_),
      reading_(link_, clock, log_) {
  sleep_.set_enabled(cfg.light_sleep);
  link_.set_listener(this);
  link_.set_quiet_log(&log_.status());  // a held IR key's repeats: not into the ring unless a laptop reads it
  maker_.set_battery(&maker_battery_);
  remote_.set_behaviour(&runner_hook_);
  remote_.set_events(&recorder_);
  runner_.set_events(&recorder_);
  remote_.set_trick_notes(this);
  remote_.set_measure(&measure_hook_);
  measure_.set_observer(this);
  intent_.set_host(this);
  remote_.set_posture_hook(&posture_hook_);  // B6, A7: be(STANDING), be(RESTING)
  host_.set_posture_hook(&host_posture_hook_);  // the laptop's POSTURE and its hold's end: the same
  remote_.set_righting(&righting_hook_);
  recorder_.set_metrics(&metrics_);
  host_.attach_metrics(*this);
  host_.attach_guard(guard_);
  host_.attach_change_gate(*this);
  guard_.set_host(this);
  guard_.set_enabled(cfg.guard);
  sound_.set_sounds(cfg.sounds, cfg.sound_count);
  sound_.set_output(cfg.sound_output);
  sound_.set_host(this);
  sound_.set_volume(cfg.sound_volume);
  sound_.set_enabled(cfg.sound);
  host_.attach_sound(sound_);
  host_.attach_tricks(*this);
  if (cfg.random != nullptr) host_.set_keys(cfg.authorized_keys, cfg.authorized_key_count, *cfg.random);
  runner_.set_clock(seconds, this);
  runner_.set_percept_source(&body_);
  runner_.set_paused(paused, this);
}

void Mind::attach_recorder(uint8_t* storage, uint32_t bytes) {
  recorder_.attach(storage, bytes, cfg_.mind_build);
  if (!recorder_.attached()) {
    logf(log_, LogLevel::Warn, "flight recorder: %u bytes is too small: nothing is recorded", (unsigned)bytes);
    return;
  }
  link_.set_frame_tap(&recorder_);
  walker_.set_observer(&recorder_);
  log_.set_tap(&recorder_);
  host_.attach_recorder(recorder_);
  logf(log_, LogLevel::Info, "flight recorder: %u MB of RAM, %u KB blocks; log history %u lines",
       (unsigned)(recorder_.flight().capacity() >> 20), (unsigned)(record::kBlockBytes >> 10), (unsigned)log_.capacity());
}

void Mind::attach_saver(record::Saver& saver) {
  saver_ = &saver;
  sleep_.set_saver(&saver);
  saver.set_metrics(this);
  host_.attach_saver(saver);
}

bool Mind::body_limp() const {
  const BodyState& b = link_.state();
  if (!b.has_telemetry || !link_.connected()) return true;
  return b.telemetry.mode == KILO_MODE_LIMP || !(b.telemetry.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED);
}

// The card saver's moment (record/saver.h). A save's calls run on the card's own core, moving or not, while
// no one else has the card (card_free: no kernel update, no body flash). A card call the loop makes itself
// (the mount, the scan, a laptop's read-back, a delete, the bench) stalls it (29-95 ms on the Pi), so those
// only in a quiet pass (safe): nothing streams to the body or moves, for kCardQuietUs.
record::Saver::Moment Mind::card_moment(uint64_t now) {
  constexpr uint64_t kCardQuietUs = 200000;
  constexpr uint64_t kCardHelloWaitUs = 3000000;  // as the boot flash check (flash/cardflash.h kHelloWaitUs)
  const BodyState& b = link_.state();
  // Not before the body's first HELLO (or 3 s without one): the card's first call mounts it,
  // which stalls the loop (1.5 s on the Pi), and the HELLO's answer was lost in that stall.
  bool booting = !b.has_hello && now - started_us_ < kCardHelloWaitUs;
  bool body_moving = b.has_telemetry && (b.telemetry.mode == KILO_MODE_STREAM || b.telemetry.mode == KILO_MODE_FALLEN ||
                                         b.telemetry.mode == KILO_MODE_CALIB || b.telemetry.mode == KILO_MODE_BOOT);
  const char* busy = booting                ? "waiting for the body's HELLO"
                     : walker_.active()     ? "a walk"
                     : player_.busy()       ? "a trick or move"
                     : intent_.moving()     ? "a posture move"
                     : measure_.active()    ? "the self-measurement"
                     : recorder_.in_run()   ? "a run"
                     : body_moving          ? "the body moving by itself (stream, fallen, calibration or boot)"
                     : remote_.busy()       ? "a remote key's action"
                     : host_.link_paused()  ? "the flasher or an update has the link"
                     : host_.flashing()     ? "a body flash"
                     : host_.updating()     ? "a kernel update"
                                            : nullptr;
  if (busy != nullptr) unsafe_at_us_ = now;
  record::Saver::Moment m;
  m.safe = busy == nullptr && now - unsafe_at_us_ >= kCardQuietUs;
  m.taken = host_.updating() ? "a kernel update" : host_.flashing() ? "a body flash" : nullptr;
  m.card_free = m.taken == nullptr;
  m.limp = body_limp();
  m.busy = busy != nullptr ? busy : "settling after a move";
  return m;
}

void Mind::start() {
  started_us_ = clock_.now_us();
  next_stats_us_ = started_us_ + cfg_.stats_period_ms * 1000u;
  if (cfg_.balance_kp >= 0) {  // balance on by default, held by nobody
    bool ok = client_set_balance(link_, true, cfg_.balance_kp);
    logf(log_, LogLevel::Info, "balance on by default (Kp %d/256)%s", (int)(cfg_.balance_kp * 256 + 0.5),
         ok ? "" : ": refused");
  }
  behaviour_on_ = cfg_.behaviour;
  runner_started_us_ = started_us_;
  if (cfg_.behaviour)
    logf(log_, LogLevel::Info, "behaviour runner: seed %u, personality %s", (unsigned)cfg_.seed,
         personality(cfg_).name);
  if (cfg_.remote) logf(log_, LogLevel::Info, "IR remote on");
  logf(log_, LogLevel::Info,
       "state estimate on; stand, sit and rest are the engine's moves from the model");
  logf(log_, LogLevel::Info,
       "righting: lying still on a side or his back for %u s he gets up by himself (the engine's get-up, "
       "%d tries, then limp); B1 asks for it too",
       (unsigned)(kAutoRightStillUs / 1000000u), intent::Intent::kMaxRightings);
  logf(log_, LogLevel::Info,
       "distance guard %s (walking forward BLUE from %d mm, RED below %d mm; otherwise BLUE below %d, RED below %d)",
       guard_.enabled() ? "on" : "off", (int)guard::kBlueMinMm, (int)guard::kRedMm, (int)guard::kBlueStillMm,
       (int)guard::kRedStillMm);
  {
    uint32_t ms = sound_.total_ms();
    if (sound_.count() == 0)
      logf(log_, LogLevel::Info, "sound: no sounds in this image%s", cfg_.sound_output == nullptr ? " (no output)" : "");
    else
      logf(log_, LogLevel::Info, "sound: %u sounds (%u.%u s) in the image, %s, volume %u",
           (unsigned)sound_.count(), (unsigned)(ms / 1000u), (unsigned)(ms / 100u % 10u), sound_.enabled() ? "on" : "off",
           (unsigned)sound_.volume());
  }
  if (saver_ != nullptr && cfg_.record_save) saver_->set_mode(1);
  link_.connect();
}

bool Mind::liveness(uint64_t now) {
  if (!behaviour_active()) return true;
  double last;
  bool ok;
  if (!runner_.last_tick(&last)) ok = now - runner_started_us_ < kRunnerStartGraceUs;
  else ok = (double)now / 1e6 - last < (double)kRunnerStallUs / 1e6;
  if (ok != stamping_)
    logf(log_, LogLevel::Warn, ok ? "behaviour runner ticking again: stamping liveness"
                                  : "behaviour runner has not ticked for 1 s: no longer stamping the link's "
                                    "liveness (the body's watchdog takes over)");
  return ok;
}

void Mind::poll() {
  uint64_t now = clock_.now_us();
  engine::begin_pass();  // the planners' slice of this pass (engine/work.h)
  watch_.begin(now);
  stamping_ = liveness(now);
  if (stamping_) link_.mark_alive();
  if (listener_ != nullptr) host_.poll();
  lap("the laptop's channel");
  recorder_.poll(player_);  // runs end their post-rolls, also while the link is paused
  lap("the flight recorder");
  if (host_.link_paused()) {  // the flasher or an update has the UART: the link and everything on it pause
    paused_ = true;
    return;
  }
  if (paused_) {  // a walk cut off by the pause cannot resume: end it now that the UART is ours again
    paused_ = false;
    if (walker_.active()) walker_.abort();
  }
  link_.poll();
  host_.collect();  // a relayed CAL or PARAM_*: the body's answer, before anyone else uses the command slot
  reading_.poll(!walker_.active() && !measure_.active());  // the slot is theirs while they set up
  stats(now);
  lap("the link");
  walker_.poll();
  lap("the walker");
  if (measure_.active() && host_controls()) measure_.stop("a laptop client taking the body");
  measure_.poll();
  lap("the self-measurement");
  player_.poll();
  {
    // A trick that ended (or was stopped) left the body in its end posture: the estimate's prior.
    const tricks::PlayResult& pr = player_.result();
    if (pr.play != prior_play_ && (pr.state == tricks::PlayState::Done || pr.state == tricks::PlayState::Failed)) {
      prior_play_ = pr.play;
      bool ended = pr.state == tricks::PlayState::Done && (pr.reason == tricks::kDone || pr.reason == tricks::kStopped);
      prior_ = ended && player_.trick() != nullptr ? intent::cmd_of_posture(player_.trick()->end_posture)
                                                   : intent::Cmd::None;
    }
  }
  lap("the trick player");
  if (intent_.active()) {
    // someone else took the body: the intent is dropped (a move under way is stopped)
    if (host_controls() && !host_intent_) intent_.cancel("a laptop client took the body");
    else if (measure_.active() && measure_.phase() != measure::Phase::Ending) intent_.cancel("the self-measurement started");
    else if (walker_.active()) intent_.cancel("a walk started");
    else if (player_.busy() && player_.result().play != intent_.known_play()) intent_.cancel("a trick started");
  }
  if (deferred_.on && !player_.busy()) {  // a posture asked while a trick played: now
    deferred_.on = false;
    if (intent_.be(deferred_.goal, deferred_.balance, deferred_who_, nullptr, (planner::real)deferred_.tempo))
      host_intent_ = str_eq(deferred_who_, "laptop");
  }
  intent_.poll();
  lap("the intent (a posture move worked out)");
  intent_.warm();
  lap("the posture moves worked out ahead");
  if (flinch_pending_ && !player_.busy()) {
    flinch_pending_ = false;
    if (!alive_.flinch()) logf(log_, LogLevel::Warn, "guard: the lean back was not played");
  }
  maker_.poll();  // the trick being made, a slice; then the stretch made ahead and the skills screened
  lap("the maker (a trick made)");
  if (cfg_.remote) remote_.poll();
  lap("the remote");
  battery_step();  // before the runner: its snapshot's tired is this pass's
  body_.poll();  // a trick the tree asked for, made by the maker
  if (behaviour_on_) runner_.poll((double)clock_.now_us() / 1e6);
  lap("the behaviour runner");
  {
    const behaviour::Choice* c = runner_.record().choice;
    bool calm = c != nullptr && (c->chosen == behaviour::kIdle || c->chosen == behaviour::kExplore);
    calm = alive_wake(calm);
    behaviour::Alive::Mode mode = behaviour_active() && !host_controls() ? behaviour::Alive::Mode::Random
                                  : idle_standing()                     ? behaviour::Alive::Mode::Standing
                                                                        : behaviour::Alive::Mode::Off;
    intent::State st = estimator_.state();
    uint8_t where = st == intent::State::Standing ? (uint8_t)KILO_POSTURE_STAND
                    : st == intent::State::Sitting ? (uint8_t)KILO_POSTURE_SIT : (uint8_t)0;
    // a key's action under way (a trick being made, a walk being stopped ...) has the body: the layer waits
    bool moving = intent_.active() || walker_.active() || remote_.busy() || remote_.trick_under_way();
    alive_.poll((double)clock_.now_us() / 1e6, mode, moving, calm, head_held(2), head_held(4), where);
  }
  lap("the alive layer (a trick made)");
  supply_step(clock_.now_us());
  head_for_walk();
  posture_moves();
  righting_step();
  // something close while a standing move of the alive layer plays: the move gives way first (back to
  // standing over a few ticks), and the guard reacts to him standing still (still(): not while it stops)
  if (player_.busy() && player_.trick() == &alive_.stand_trick() && guard_.zone() != guard::Zone::Green &&
      !player_.stopping())
    alive_.stop();
  guard_.poll();
  lap("the guard");
  recorder_.poll(player_);
  {
    record::Saver::Moment cm = card_moment(clock_.now_us());
    card_safe_ = cm.safe;
    if (saver_ != nullptr) saver_->poll(cm);
  }
  lap("the card saver");
  power::Activity act;  // after the saver: a save it was asked for has started by now
  act.busy = walker_.active() || player_.busy() || remote_.busy() || measure_.active() || behaviour_active() ||
             intent_.moving();
  act.host_events = host_.stats().accepted + host_.stats().requests;
  act.host_clients = listener_ != nullptr ? host_.clients() : 0;
  act.host_holds = host_controls();
  act.lying_rest = lying_rest();
  sleep_.poll(act);
  sound_events();
  ready_step();
  signal_events();
  eyes_step();
  sound_.poll();
  lap("sleep, signals and sound");
  pass_end();
}

void Mind::lap(const char* what) { watch_.part(what, clock_.now_us()); }

// A pass longer than a tick while the link is up: a warning naming its longest part (util/pass_watch.h).
// In a quiet pass (the card saver's: nothing streams or moves) only one longer than the saver's own limit.
void Mind::pass_end() {
  uint64_t now = clock_.now_us();
  const BodyState& b = link_.state();
  if (!watch_.end(now, b.has_hello && b.alive(now, kBodyLostUs), card_safe_)) return;
  if (card_safe_)
    logf(log_, LogLevel::Warn,
         "loop: a quiet pass took %u ms with the link up (nothing streaming; its watchdog stops him after "
         "500 ms): %u ms of it in %s; %u such passes since the start",
         (unsigned)(watch_.total_us() / 1000u), (unsigned)(watch_.worst_us() / 1000u), watch_.worst(),
         (unsigned)watch_.long_passes());
  else
    logf(log_, LogLevel::Warn,
         "loop: a pass took %u ms with the link up (the board plays 60 ms ahead, its watchdog stops him after "
         "500 ms): %u ms of it in %s; %u such passes since the start",
         (unsigned)(watch_.total_us() / 1000u), (unsigned)(watch_.worst_us() / 1000u), watch_.worst(),
         (unsigned)watch_.long_passes());
}

// ---- low battery ----------------------------------------------------------------------------

bool Mind::rested_pct(double* pct) const {
  const BodyState& b = link_.state();
  uint16_t mv;
  if (!b.has_telemetry || (b.telemetry.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY) || !sleep_.rested_mv(&mv)) return false;
  *pct = battery_percent(mv);
  return true;
}

bool Mind::rested_mv(uint16_t* mv) {
  const BodyState& b = link_.state();
  if (!b.has_telemetry || (b.telemetry.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY)) return false;
  return sleep_.rested_mv(mv);
}

// Tired (power/battery.h tired, the one answer to "is the battery low"): the pack at rest close to where a
// key's move would be refused, or the body in LOW_BATT; whether or not the behaviour runner is on. The eyes
// turn orange (the guard) and the behaviour rests (its snapshot's tired). Judged before the runner's tick, so
// both change in the same pass.
void Mind::battery_step() {
  const BodyState& b = link_.state();
  if (b.has_telemetry && b.telemetry.batt_mv != 0 && !(b.telemetry.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY))
    last_batt_mv_ = b.telemetry.batt_mv;
  bool low_mode = b.has_telemetry && b.telemetry.mode == KILO_MODE_LOW_BATT;
  uint16_t mv = 0;
  bool has = rested_mv(&mv);
  uint16_t need = power::keys_need_mv(cfg_.battery_moves);
  bool now = power::tired(tired_, low_mode, has, mv, need);
  if (now && !tired_) {
    if (low_mode && !power::tired(false, false, has, mv, need))
      logf(log_, LogLevel::Info, "battery: tired (the body's LOW_BATT mode): the eyes orange while the way is clear");
    else
      logf(log_, LogLevel::Info,
           "battery: tired (%u mV at rest, under %u: close to refusing moves, a key's move needs %u): the eyes "
           "orange while the way is clear",
           (unsigned)mv, (unsigned)power::tired_under_mv(need), (unsigned)need);
  } else if (!now && tired_) {
    if (has)
      logf(log_, LogLevel::Info, "battery: no longer tired (%u mV at rest, %u clears it)", (unsigned)mv,
           (unsigned)power::tired_clear_mv(need));
    else
      logf(log_, LogLevel::Info, "battery: no longer tired (no battery reading: USB power?)");
  }
  tired_ = now;
  guard_.set_tired(tired_);
}

// What plays now, for a warning: "playing rear_up (1840 ms in)", "walking", "a posture move", "at rest".
void Mind::what_plays(char* out, uint32_t n) {
  uint64_t now = clock_.now_us();
  if (player_.busy() && player_.trick() != nullptr)
    format(out, n, "playing %s (%u ms in)", player_.trick()->name,
           player_.played_at_us() != 0 && now > player_.played_at_us()
               ? (unsigned)((now - player_.played_at_us()) / 1000u)
               : 0u);
  else if (walker_.active())
    format(out, n, "walking");
  else if (intent_.moving())
    format(out, n, "a posture move");
  else
    format(out, n, "at rest");
}

// The pack for a warning: "pack 6123 mV (filtered), 7012 mV at rest".
void Mind::pack_now(char* out, uint32_t n) {
  uint16_t rested = 0;
  if (last_batt_mv_ == 0)
    format(out, n, "no pack reading");
  else if (sleep_.rested_mv(&rested))
    format(out, n, "pack %u mV (filtered), %u mV at rest", (unsigned)last_batt_mv_, (unsigned)rested);
  else
    format(out, n, "pack %u mV (filtered)", (unsigned)last_batt_mv_);
}

// The Pi's under-voltage flag, once a second (GET_THROTTLED: bit 0 under-voltage now, 1 the ARM's frequency
// capped, 2 throttled, 3 the soft temperature limit; bits 16..19 the same since boot). A now-bit coming on,
// or a since-boot bit with none now (it came and went between two looks), is a warning with the pack and
// what plays; the now-bits clearing is a line. The red power light on the Pi board goes out with bit 0.
void Mind::supply_step(uint64_t now) {
  if (now < throttled_next_us_) return;
  throttled_next_us_ = now + kThrottledEveryUs;
  uint32_t bits = 0;
  if (!sleep_.throttled(&bits)) return;
  constexpr uint32_t kSeen = 0xF000Fu;
  uint32_t was = throttled_known_ ? throttled_ & kSeen : 0u;
  bool first = !throttled_known_;
  throttled_known_ = true;
  throttled_ = bits;
  if (first && bits == 0) {
    logf(log_, LogLevel::Info, "power: the Pi's supply: no under-voltage (get_throttled 0x0), its flag read once a second");
    recorder_.pi_power(KILO_PI_POWER_EVENT_FIRST, bits);
    return;
  }
  if ((bits & kSeen) == was) return;
  char pack[64], plays[64];
  pack_now(pack, sizeof pack);
  what_plays(plays, sizeof plays);
  uint32_t now_bits = bits & 0xFu, new_since = (bits & ~was) & 0xF0000u;
  recorder_.pi_power((now_bits & ~was)                      ? KILO_PI_POWER_EVENT_NOW
                     : (new_since != 0 && now_bits == 0) ? KILO_PI_POWER_EVENT_BETWEEN
                     : now_bits == 0                     ? KILO_PI_POWER_EVENT_BACK
                                                         : KILO_PI_POWER_EVENT_NOW,
                     bits);
  if (now_bits & ~was)
    logf(log_, LogLevel::Warn, "power: the Pi's supply: %s now (get_throttled 0x%x); %s; %s",
         (bits & 1u) ? "under-voltage" : ((bits & 6u) ? "the ARM throttled" : "at its soft temperature limit"),
         (unsigned)bits, pack, plays);
  else if (new_since != 0 && now_bits == 0)
    logf(log_, LogLevel::Warn, "power: the Pi's supply: %s between two looks, gone now (get_throttled 0x%x); %s; %s",
         (new_since & 0x10000u) ? "under-voltage" : "throttled", (unsigned)bits, pack, plays);
  else if (now_bits == 0)
    logf(log_, LogLevel::Info, "power: the Pi's supply: back, nothing now (get_throttled 0x%x); %s; %s", (unsigned)bits,
         pack, plays);
}

// ---- Kilo's sounds ----------------------------------------------------------

bool Mind::trick_playing() const {
  return player_.busy() && !alive_.move_playing();
}

// The alive layer's Standing mode (behaviour/alive.h): the runner off, nothing asked of him for
// behaviour::kIdleStandS (no key, no walk, no posture move, no trick but the layer's own moves, the remote
// idle, the guard only watching), no laptop holding the body, not frozen, not measuring, awake. Whether he
// is standing is the layer's (the posture latched) and the state estimate's.
bool Mind::idle_standing() {
  uint64_t now = clock_.now_us();
  uint32_t keys = metrics_.keys + metrics_.key_repeats;
  const BodyState& b = link_.state();
  bool powered = b.has_telemetry && (b.telemetry.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) != 0 &&
                 b.telemetry.mode != KILO_MODE_LIMP;
  bool busy = keys != idle_keys_ || !powered || remote_.busy() || remote_.frozen() || walker_.active() || intent_.active() ||
              measure_.active() || host_controls() || guard_.action() != guard::Action::Watch ||
              sleep_.state() != power::State::Awake || (player_.busy() && !alive_.move_playing()) ||
              guard_.zone() != guard::Zone::Green ||
              behaviour_active();
  idle_keys_ = keys;
  if (busy || idle_since_us_ == 0) idle_since_us_ = now;
  return now - idle_since_us_ >= (uint64_t)(behaviour::kIdleStandS * 1e6);
}

uint8_t Mind::say(const char* name, const char* why, bool always) {
  if (!always && (trick_playing() || host_controls())) return KILO_SOUND_RESULT_OK;  // quiet now: not asked
  return sound_.request(name, why);
}

// The events' sounds, once a pass: light sleep's start and end, the guard backing off, the behaviour's chatter.
void Mind::sound_events() {
  bool asleep = sleep_.asleep();
  if (asleep != was_asleep_) {
    was_asleep_ = asleep;
    sound_.suspend(asleep);
    if (!asleep) signal(signals::Signal::Ready, "wake");
  }
  if (guard_.hisses() != hisses_said_) {  // RED: backing off, leaning back, a turn stopped: once per event
    hisses_said_ = guard_.hisses();
    signal(signals::Signal::GuardRed, "guard red");
  }
  sound::Chatter::Mode mode = sound::Chatter::Mode::None;
  if (behaviour_active() && !host_controls()) {
    if (alive_.sitting() || sitting_variant_) mode = sound::Chatter::Mode::Sitting;
    else if (alive_.standing()) mode = sound::Chatter::Mode::Standing;
  }
  const char* what = chatter_.poll((double)clock_.now_us() / 1e6, mode, trick_playing() || sound_.busy());
  if (what != nullptr) say(what, "behaviour");
}

// ---- the signals: the eyes first, the sound if a speaker is connected ----

void Mind::signal(signals::Signal s, const char* why) {
  char l[80];
  format(l, sizeof l, "signal %s why=%s", signals::signal_name(s), why);
  logf(log_, LogLevel::Info, "%s", l);
  recorder_.note(l);
  eyes_.show(s, clock_.now_us());
  const char* sound = signals::signal_sound(s);
  if (sound != nullptr) say(sound, why, true);
}

// Ready, once: the body alive and no card flash check under way. The remote is polled on every pass
// from the first (cfg_.remote), so from here keys are acted on.
void Mind::ready_step() {
  if (ready_said_ || ready_held_) return;
  const BodyState& b = link_.state();
  if (!b.has_hello || b.proto_ok != 1 || !b.alive(clock_.now_us(), kBodyLostUs)) return;
  ready_said_ = true;
  signal(signals::Signal::Ready, "ready");
}

// Once a pass: the remote's refused and failed keys, the end of B1's righting, a run saved to the card.
void Mind::signal_events() {
  if (remote_.failures() != key_failures_seen_) {
    key_failures_seen_ = remote_.failures();
    if (remote_.battery_refusals() != key_battery_seen_) signal(signals::Signal::RefusedBattery, "key refused: battery");
    else signal(signals::Signal::Refused, "key refused");
    key_battery_seen_ = remote_.battery_refusals();
  }
  if (righting_on_ && !intent_.active()) {
    righting_on_ = false;
    if (intent_.reached()) signal(signals::Signal::Done, "righting done");
    else if (!gave_up_said_ && !righting_battery_ && intent_.counters().cancelled == righting_cancels_)
      signal(signals::Signal::Failed, "righting failed");  // (a key that stopped it: nothing; gave up: GaveUp;
                                                           // the battery: RefusedBattery, said already)
  }
}

// The eyes: what the eye language says now, as SET_EYES (when the body has eyes).
void Mind::eyes_step() {
  uint64_t now = clock_.now_us();
  bool busy = measure_.active() || remote_.measure_pending() || (righting_on_ && intent_.active());
  signals::State st = {guard_.eyes(), sleep_.asleep(), busy};
  eye_driver_.poll(eyes_.look(st, now), guard_.eyes_driven(), now);
}

void Mind::measure_end(const char* line, const char* reason, bool ok) {
  recorder_.measure_end(line, reason, ok);
  if (ok) signal(signals::Signal::Done, "measurement done");
  else if (!str_eq(reason, "STOPPED")) signal(signals::Signal::Failed, "measurement stopped itself");
}

void Mind::stats(uint64_t now) {
  const Request& r = link_.req();
  if (stats_asked_ && !(r.type == KILO_MSG_STATS_REQ && r.seq == stats_seq_ && r.state == RequestState::Waiting)) {
    stats_asked_ = false;
    if (r.type == KILO_MSG_STATS_REQ && r.seq == stats_seq_ && r.state == RequestState::Done &&
        r.reply_len == sizeof(kilo_stats_t)) {
      kilo_stats_t st;
      mem_copy(&st, r.reply, sizeof st);
      logf(log_.status(), LogLevel::Info,
           "body STATS: uptime %u s overruns %u max tick %u us rx_crc_err %u rx_overflow %u pose_dropped %u "
           "pose_underruns %u batt_scale %u pm",
           (unsigned)st.uptime_s, st.overruns, st.max_tick_us, st.rx_crc_err, st.rx_overflow, st.pose_dropped,
           st.pose_underruns, (unsigned)st.batt_scale_pm);
      // The first answer: the board up much longer than this mind kept its power while the Pi started again
      // (its supply dipped under a load and came back, or it rebooted itself after a kernel update).
      uint32_t mind_s = (uint32_t)((now - started_us_) / 1000000u);
      if (!body_ahead_checked_) {
        body_ahead_checked_ = true;
        if (st.uptime_s > mind_s + kBodyAheadS) {
          char pack[64];
          pack_now(pack, sizeof pack);
          logf(log_, LogLevel::Warn,
               "power: the Pi started again while the board kept its power: the board is up %u s, this mind %u s "
               "(the Pi's supply failed and came back, or a kernel update rebooted it); %s",
               (unsigned)st.uptime_s, (unsigned)mind_s, pack);
          recorder_.pi_power(KILO_PI_POWER_EVENT_RESTARTED, throttled_, st.uptime_s, mind_s);
        }
      }
    }
  }
  if (cfg_.stats_period_ms == 0 || now < next_stats_us_) return;
  next_stats_us_ += cfg_.stats_period_ms * 1000u;
  if (next_stats_us_ <= now) next_stats_us_ = now + cfg_.stats_period_ms * 1000u;
  if (link_.state().has_hello && !stats_asked_ && link_.request(KILO_MSG_STATS_REQ, nullptr, 0)) {
    stats_asked_ = true;
    stats_seq_ = link_.req().seq;
  }
}

// ---- the link's notices ----------------------------------------------------------------------

void Mind::on_connection(bool connected, bool alive) {
  if (tap_ != nullptr) tap_->on_connection(connected, alive);
}

void Mind::on_hello(const kilo_hello_t& hello, bool solicited) {
  if (tap_ != nullptr) tap_->on_hello(hello, solicited);
}

// The state estimate's prior (mind.h).
intent::Cmd Mind::intent_cmd() const {
  const Goal* g = const_cast<SerialLink&>(link_).goal(KILO_MSG_SET_POSTURE);
  if (g != nullptr && g->len >= 2) return intent::cmd_of_posture(g->payload[1]);
  if (walker_.active() || measure_.active() || player_.busy()) return intent::Cmd::None;
  return prior_;
}

// The state estimate, every TELEMETRY: it only reads. A change is a log line, a MARK and a counter.
void Mind::estimate_step(const kilo_telemetry_t& t) {
  if (const_cast<SerialLink&>(link_).goal(KILO_MSG_SET_POSTURE) != nullptr || walker_.active() || measure_.active())
    prior_ = intent::Cmd::None;  // (a later trick's end, or the fall reflex's, sets it again)
  intent::Cmd cmd = intent_cmd();
  intent::Sample s = {link_.state().telemetry_at_us, t.pitch, t.roll, t.rate_pitch, t.rate_roll, t.rate_yaw, t.mode,
                      cmd};
  intent::State before = estimator_.state();
  if (!estimator_.feed(s)) return;
  const intent::Estimate& e = estimator_.estimate();
  if ((int)e.state < intent::kStates) state_entered_[(int)e.state]++;
  char p[12], r[12];
  format_fixed(p, sizeof p, (int32_t)t.pitch * 10 / 16, 1, true);
  format_fixed(r, sizeof r, (int32_t)t.roll * 10 / 16, 1, true);
  logf(log_, LogLevel::Info, "state: %s -> %s (pitch %s roll %s, asked %s, confidence %u)", intent::state_name(before),
       intent::state_name(e.state), p, r, intent::cmd_name(cmd), (unsigned)e.confidence);
  recorder_.estimate((uint8_t)e.state, (uint8_t)before, (uint8_t)cmd, (uint8_t)e.confidence, t.pitch, t.roll);
}

void Mind::intent_moves() { percepts_.notify_self_motion(seconds(this), kPostureMoveS); }

void Mind::intent_gave_up_down() {
  gave_up_said_ = true;
  signal(signals::Signal::GaveUp, "righting gave up");
}

// ---- righting ------------------------------------------------------------

// The body has no get-up of its own (protocol 3): after a fall its reflex holds him, lays him down and
// lets go; a righting move is a FALL_OK stream, which takes the joints from the reflex. The mind's own
// planned move on the one model: the intent "be standing" from a side or his back (intent/intent.h Right),
// asked by B1 or by righting_step().
const char* Mind::right_him(const char* who) {
  intent::State st = estimator_.state();
  if (st != intent::State::OnLeftSide && st != intent::State::OnRightSide && st != intent::State::OnBack) {
    format(right_why_, sizeof right_why_, "he is %s: the get-up is only from a side or his back",
           intent::state_name(st));
    return right_why_;
  }
  const char* why = nullptr;
  if (!intent_.be(intent::State::Standing, -1, who, &why)) return why != nullptr ? why : "refused";
  righting_on_ = true;  // the eyes: busy until it ends, then done or failed (signal_events)
  gave_up_said_ = false;
  righting_battery_ = false;
  righting_cancels_ = intent_.counters().cancelled;
  lie_spent_ = true;  // this lying spell's get-up is asked for: not again by itself until he is up
  return nullptr;
}

const char* Mind::RightingHookImpl::start() { return m_.right_him("remote B1"); }

uint16_t Mind::move_min_mv(const char* move, uint16_t* plays) const {
  return power::move_min_mv(cfg_.battery_moves, move, tricks::move_design(move), plays);
}

bool Mind::move_battery(const char* move, char* why, uint32_t n) {
  const BodyState& b = link_.state();
  if (b.has_telemetry && (b.telemetry.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY)) return true;  // on USB power
  uint16_t mv = b.has_telemetry ? b.telemetry.batt_mv : 0;
  uint16_t rested = 0;
  bool at_rest = sleep_.rested_mv(&rested);
  if (at_rest) mv = rested;
  uint16_t plays = 0;
  uint16_t need = move_min_mv(move, &plays);
  if (b.has_telemetry && mv >= need) return true;
  power::battery_refusal(why, n, mv, at_rest, need, plays);
  recorder_.trick_refused(move, why);
  return false;
}

// The battery for one get-up try (move_battery("pop")): refused, the eyes' orange flashes; the intent logs
// the numbers.
bool Mind::battery_allows(const char* move, char* why, uint32_t n) {
  if (move_battery(move, why, n)) return true;
  righting_battery_ = true;
  signal(signals::Signal::RefusedBattery, "get-up refused: battery");
  return false;
}

// Automatic righting, once a pass: lying on a side or his back, settled, as still as on a floor for
// kAutoRightStillUs, he gets up by himself with the same move as B1. Not: in the first kAutoRightBootUs, with
// the state estimate unsure, while carried or held (not that still), during the self-measurement, while a
// laptop holds control, while anything else moves him, after this lying spell's get-up (tried, given up,
// refused for the battery, stopped by a key) until he is up again. The battery is judged per try (the
// intent asks battery_allows). Why it waits is logged once a spell and on each change.
void Mind::righting_step() {
  uint64_t now = clock_.now_us();
  const intent::Estimate& e = estimator_.estimate();
  bool down = e.state == intent::State::OnLeftSide || e.state == intent::State::OnRightSide ||
              e.state == intent::State::OnBack;
  if (!down) {
    if (!intent::fallen(e.state) && e.state != intent::State::Moving && e.state != intent::State::Unknown) {
      lie_spent_ = false;  // up again: the next fall's get-up is his own again
      lie_held_ = nullptr;
    }
    lie_still_since_ = 0;
    return;
  }
  // stillness as on a floor: every rate small and the attitude steady, every TELEMETRY
  const BodyState& b = link_.state();
  if (b.has_telemetry && b.telemetry_count != lie_tel_) {
    lie_tel_ = b.telemetry_count;
    const kilo_telemetry_t& t = b.telemetry;
    auto small = [](int16_t v, int16_t lim) { return v < lim && v > -lim; };
    bool still = small(t.rate_pitch, kAutoRightRateA16) && small(t.rate_roll, kAutoRightRateA16) &&
                 small(t.rate_yaw, kAutoRightRateA16);
    if (still && lie_still_since_ != 0)
      still = small((int16_t)(t.pitch - lie_pitch_), kAutoRightDriftA16) &&
              small((int16_t)(t.roll - lie_roll_), kAutoRightDriftA16);
    if (!still) lie_still_since_ = 0;
    else if (lie_still_since_ == 0) {
      lie_still_since_ = now;
      lie_pitch_ = t.pitch;
      lie_roll_ = t.roll;
    }
  }
  const char* held = lie_spent_                               ? "this spell's get-up is over: B1 asks again"
                     : now - started_us_ < kAutoRightBootUs   ? "just after the start"
                     : e.confidence < kAutoRightConfidence    ? "the state estimate is not sure"
                     : measure_.active() || remote_.measure_pending() ? "the self-measurement"
                     : host_controls()                        ? "a laptop holds control"
                     : intent_.active() || player_.busy() || walker_.active() ? "another move"
                     : lie_still_since_ == 0 || !estimator_.settled() ? "not lying still (carried or held?)"
                     : now - lie_still_since_ < kAutoRightStillUs ? "lying still, not long enough yet"
                                                                  : nullptr;
  if (held != nullptr) {
    // (the spell's own get-up under way is not "over")
    bool quiet = held == lie_held_ || str_starts(held, "lying still") || (lie_spent_ && intent_.active());
    if (quiet && lie_spent_ && intent_.active()) return;  // said once it has ended, if he is still down
    if (!quiet) logf(log_, LogLevel::Info, "righting: he is %s, not by himself yet: %s", intent::state_name(e.state), held);
    lie_held_ = held;
    return;
  }
  logf(log_, LogLevel::Info, "righting: he has lain %s and still for %u ms: he gets up by himself (as B1)",
       intent::state_name(e.state), (unsigned)((now - lie_still_since_) / 1000u));
  const char* why = right_him("automatic");
  if (why != nullptr) {
    logf(log_, LogLevel::Warn, "righting: the automatic get-up did not start: %s", why);
    lie_spent_ = true;
    return;
  }
  auto_rightings_++;
}

// A posture by name (mind.h): stand, sit and rest (and balance: stand with the board's balance on) are
// intents, the engine's moves from the model; the rest are the board's own states:
// CALIB (every joint at its zero, for calibrating), LIMP (servos off),
// STANCE (the IK stand a walk and the random mode's standing poses start from).
bool Mind::posture(const char* name, int8_t balance, const char* who, double tempo) {
  intent::State goal = str_eq(name, "stand") || str_eq(name, "balance") ? intent::State::Standing
                       : str_eq(name, "sit") ? intent::State::Sitting
                       : str_eq(name, "rest") ? intent::State::Resting
                                              : intent::State::Unknown;
  if (goal != intent::State::Unknown) {
    if (str_eq(name, "balance") && balance < 0) balance = 1;
    // a trick playing (not an intent's move): the posture waits for its end, as a SET_POSTURE goal always
    // has (the player holds it back), then goes the same way (deferred_posture_, poll()); one of the alive
    // layer's small moves is stopped for it at once (back to its posture over a few ticks)
    if (alive_.move_playing()) alive_.stop();
    if (player_.busy() && !intent_.active()) {
      deferred_ = {true, goal, balance, tempo};
      format(deferred_who_, sizeof deferred_who_, "%s", who != nullptr ? who : "");
      return true;
    }
    deferred_.on = false;
    bool ok = intent_.be(goal, balance, who, nullptr, (planner::real)tempo);
    if (ok) host_intent_ = str_eq(who, "laptop");
    return ok;
  }
  intent_.cancel("another posture was asked for");
  return client_posture(link_, &walker_, name, balance);
}

void Mind::on_telemetry(const kilo_telemetry_t& t) {
  estimate_step(t);
  player_.on_telemetry(t);
  walker_.on_telemetry(t);
  measure_.on_telemetry(t);
  sleep_.on_telemetry(t);
  double tilt = head_tilt_now();
  guard_.on_telemetry(t, tilt, lying(t));
  if (t.batt_mv != 0 && !(t.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY)) {
    metrics_.battery_mv = t.batt_mv;
    if (metrics_.battery_min_mv == 0 || t.batt_mv < metrics_.battery_min_mv) metrics_.battery_min_mv = t.batt_mv;
  }
  // every TELEMETRY, at its arrival time
  // the distance sensor sees the floor when the head points down (a trick's head, SIT's, a look): where the
  // model has the floor, the reading is the floor, not someone near (wave_head startled him and
  // was cut after 0.45 s); the guard ignores it the same way (guard.h)
  kilo_telemetry_t tp = t;
  double floor = guard_.floor_mm();
  if (tp.dist_mm != 0 && (floor < 0 || (floor > 0 && tp.dist_mm >= floor))) tp.dist_mm = 0;
  const perception::PerceptEvents& ev = percepts_.update(tp, (double)link_.state().telemetry_at_us / 1e6);
  for (int i = 0; i < ev.n; i++) {
    const perception::PerceptEvent& e = ev.e[i];
    // Status: a hand near the sensor makes these several times a second (in the ring while a laptop reads it)
    logf(log_.status(), LogLevel::Info, "percept %s%s%s", perception::percept_name(e.kind),
         e.direction != perception::TiltDirection::None ? " " : "", perception::tilt_direction_name(e.direction));
  }
  if (tap_ != nullptr) tap_->on_telemetry(t);
}

void Mind::on_event(const kilo_event_t& e) {
  walker_.on_event(e);
  measure_.on_event(e);
  host_.on_body_event(e);
  player_.on_event(e);
  // the state estimate's prior when no posture goal is latched (intent_cmd())
  if (e.code == KILO_EVENT_FELL) {
    prior_ = intent::Cmd::None;
  } else if (e.code == KILO_EVENT_LYING) {
    prior_ = intent::Cmd::Rest;  // the body's fall reflex lays him down (REST), then LIMP
  }
  if (n_events_ == behaviour::Snapshot::kEvents) {
    for (int i = 1; i < n_events_; i++) events_[i - 1] = events_[i];
    n_events_--;
  }
  events_[n_events_++] = {e.code, e.arg, e.tick, e.epoch};
  event_count_++;
  metrics_.events++;
  if (e.code == KILO_EVENT_FELL) metrics_.falls++;
  if (e.code == KILO_EVENT_LYING) metrics_.lying++;
  if (e.code == KILO_EVENT_WATCHDOG) metrics_.watchdogs++;
  if (e.code == KILO_EVENT_LOW_BATTERY) metrics_.low_battery++;
  if (e.code == KILO_EVENT_IR_KEY) sleep_.key((uint16_t)e.arg, cfg_.remote && !host_controls());  // wakes first
  if (e.code == KILO_EVENT_IR_KEY) ir_key(e);
  if (tap_ != nullptr) tap_->on_event(e);
}

void Mind::on_reboot(const kilo_hello_t* hello, const char* why) {
  metrics_.body_reboots++;
  // Not flashed, not asked for: the board lost its supply or hung (a brown-out keeps its RAM and reads as
  // WARM_UNEXPECTED, a deeper one as COLD). Its last reading and what played are the low pack's evidence.
  if (hello != nullptr && last_batt_mv_ != 0 && (hello->reset_cause == KILO_RESET_CAUSE_COLD ||
                           hello->reset_cause == KILO_RESET_CAUSE_WARM_UNEXPECTED)) {
    char pack[64], plays[64];
    pack_now(pack, sizeof pack);
    what_plays(plays, sizeof plays);
    logf(log_, LogLevel::Warn, "power: the board restarted under the Pi (reset %s): last %s; %s",
         reset_cause_name(hello->reset_cause), pack, plays);
  }
  reading_.restart();  // the body started again: its calibration, params and streams read again
  if (tap_ != nullptr) tap_->on_reboot(hello, why);
}

void Mind::on_goals_cleared(const char* reason, uint32_t count) {
  if (tap_ != nullptr) tap_->on_goals_cleared(reason, count);
}

void Mind::on_refused(uint8_t goal_type, uint8_t reason) {
  char what[40];
  format(what, sizeof what, "goal %s %s", msg_name(goal_type), ack_status_name(reason));
  metrics_.refusals.add(what);
  if (tap_ != nullptr) tap_->on_refused(goal_type, reason);
}

// EVENT IR_KEY: which keys reach the remote (remote/remote.h)
void Mind::ir_key(const kilo_event_t& e) {
  if (!cfg_.remote) return;
  uint16_t arg = (uint16_t)e.arg;
  char text[48];
  remote::describe(arg, text, sizeof text);
  const remote::Key* key = remote::action_for(arg);
  if (remote::key_repeat(arg)) metrics_.key_repeats++;
  else metrics_.keys++;
  if (key == nullptr) {  // a held-key repeat (status: every ~110 ms while held) or another remote's key
    logf(remote::key_repeat(arg) ? log_.status() : log_, LogLevel::Debug, "remote %s: ignored", text);
    if (!remote::key_repeat(arg)) {  // (a repeat's EVENT is in the stream: ignored by rule)
      metrics_.keys_ignored++;
      recorder_.key_outcome(arg, "?", "", KILO_KEY_OUTCOME_IGNORED, KILO_KEY_REASON_NONE, "");
    }
    return;
  }
  for (int k = 0; k < remote::kKeys && k < 32; k++)
    if (&remote::kKeyTable[k] == key) metrics_.key_counts[k]++;
  remote_.key_seen(*key);  // C5's second press must follow C5 with no other key between (remote.h)
  if (measure_.active() && !host_controls()) {  // every key stops the self-measurement first (remote.h, C5 twice)
    metrics_.keys_acted++;
    recorder_.key_arrived(arg, key->grid, key->label);
    remote_.perform(*key, arg);
    return;
  }
  if (key->kind == remote::Kind::Ignore) {  // C1 (A1 unless switched on)
    logf(log_, LogLevel::Info, "remote %s: no action on this key", text);
    recorder_.key_outcome(arg, key->grid, key->label, KILO_KEY_OUTCOME_NO_ACTION, KILO_KEY_REASON_NONE, "");
    metrics_.keys_no_action++;
    return;
  }
  if (host_controls()) {  // the laptop's controller has the body: refused, and the person beside him sees it
    logf(log_, LogLevel::Info, "remote %s: refused (a laptop client holds the body)", text);
    recorder_.key_outcome(arg, key->grid, key->label, KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_LAPTOP,
                          "a laptop client holds the body");
    metrics_.keys_laptop++;
    signal(signals::Signal::Refused, "key refused: a laptop client holds the body");
    return;
  }
  char guard_why[112];
  if (forward_key(*key) && guard_.refuses_forward(guard_why, sizeof guard_why)) {  // the distance guard: only the safe directions
    char why[192];
    format(why, sizeof why, "remote %s: refused (distance guard %s; turn, back up or B6)", text, guard_why);
    logf(log_, LogLevel::Info, "%s", why);
    recorder_.key_outcome(arg, key->grid, key->label, KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_DISTANCE_GUARD,
                          guard_why);
    guard_.count_refused();
    metrics_.refusals.add("guard forward key");
    signal(signals::Signal::Refused, "distance guard");
    return;
  }
  metrics_.keys_acted++;
  guard_.key_took_over();  // a key the guard lets through overrides what it was doing (it keeps holding)
  recorder_.key_arrived(arg, key->grid, key->label);  // its outcome follows (the remote's)
  if (intent_.righting() && intent::fallen(estimator_.state()) && key->kind != remote::Kind::Righting)
    intent_.cancel("a key was pressed while righting");  // any other key stops it (and he stays down: B1 again)
  remote_.perform(*key, arg);  // its action, or its refusal (the refused signal: signal_events)
}

// ---- the session metrics (METRICS, kilo metrics --host; saved with the log) --------------

namespace {

void named(char* out, uint32_t n, size_t* len, const record::NamedCounts& c) {
  for (uint32_t i = 0; i < c.n(); i++) *len += format(out + *len, n - *len, " %s=%u", c.name(i), (unsigned)c.count(i));
  if (c.other() != 0) *len += format(out + *len, n - *len, " other=%u", (unsigned)c.other());
}

}  // namespace

// 0-10 the Mind's, then the power lines (11-14), then sound (15): test_power and test_guard index them.
uint32_t Mind::metric_lines() { return 11 + power::Sleep::kMetricLines + 4; }

void Mind::metric_line(uint32_t i, char* out, uint32_t n) {
  const record::Metrics& m = metrics_;
  uint64_t now = clock_.now_us();
  size_t len = 0;
  out[0] = '\0';
  switch (i) {
    case 0:
      format(out, n, "session: uptime_s=%u mind_build=%08x boot=%u", (unsigned)((now - started_us_) / 1000000u),
             (unsigned)cfg_.mind_build, saver_ != nullptr ? (unsigned)saver_->boot() : 0u);
      return;
    case 1:
      len = format(out, n, "keys: pressed=%u acted=%u ignored=%u no_action=%u laptop_held=%u repeats=%u failed=%u",
                   (unsigned)m.keys, (unsigned)m.keys_acted, (unsigned)m.keys_ignored, (unsigned)m.keys_no_action,
                   (unsigned)m.keys_laptop, (unsigned)m.key_repeats, (unsigned)remote_.failures());
      for (int k = 0; k < remote::kKeys && k < 32; k++)
        if (m.key_counts[k] != 0)
          len += format(out + len, n - len, " %s=%u", remote::kKeyTable[k].grid, (unsigned)m.key_counts[k]);
      return;
    case 2:
      len = format(out, n, "walks: started=%u ok=%u holds=%u catches=%u", (unsigned)m.walks, (unsigned)m.walks_ok,
                   (unsigned)m.walk_holds, (unsigned)m.walk_catches);
      named(out, n, &len, m.walk_ends);
      return;
    case 3:
      len = format(out, n, "tricks: started=%u", (unsigned)m.tricks);
      named(out, n, &len, m.trick_ends);
      // what the watch saw (every move against the model's attitude), before the names (the line's end may
      // be cut): always there, so that a boot's summary cannot read as all well when he was off balance
      len += format(out + len, n - len, " | off_balance=%u", (unsigned)m.off_balance.total());
      named(out, n, &len, m.off_balance);
      len += format(out + len, n - len, " | model_refused=%u", (unsigned)m.model_refused.total());
      named(out, n, &len, m.model_refused);
      len += format(out + len, n - len, " | overload=%u", (unsigned)m.overload.total());
      named(out, n, &len, m.overload);
      len += format(out + len, n - len, " | adapted=%u", (unsigned)m.adapted.total());
      named(out, n, &len, m.adapted);
      len += format(out + len, n - len, " |");
      named(out, n, &len, m.trick_names);
      return;
    case 4:
      len = format(out, n, "refusals: total=%u", (unsigned)m.refusals.total());
      named(out, n, &len, m.refusals);
      return;
    case 5:
      format(out, n, "body: falls=%u lying=%u watchdog=%u low_battery=%u events=%u reboots=%u battery_mv=%u "
                     "battery_min_mv=%u",
             (unsigned)m.falls, (unsigned)m.lying, (unsigned)m.watchdogs, (unsigned)m.low_battery,
             (unsigned)m.events, (unsigned)m.body_reboots, (unsigned)m.battery_mv, (unsigned)m.battery_min_mv);
      return;
    case 6: {
      const LinkStats& s = link_.stats();
      format(out, n, "link: rx=%u tx=%u heartbeats=%u decode_errors=%u crc=%u cobs=%u overflow=%u tx_deferred=%u "
                     "tx_short=%u",
             (unsigned)s.frames_rx, (unsigned)s.frames_tx, (unsigned)s.heartbeats, (unsigned)s.decode_error_total(),
             (unsigned)s.decode_errors[KILO_FRAME_BAD_CRC], (unsigned)s.decode_errors[KILO_FRAME_BAD_COBS],
             (unsigned)s.decode_errors[KILO_FRAME_OVERFLOW], (unsigned)s.tx_deferred, (unsigned)s.tx_short);
      return;
    }
    case 7: {
      const record::FlightStore& f = recorder_.flight();
      format(out, n, "record: ram_used=%u ram_capacity=%u blocks=%u dropped_blocks=%u records=%u heartbeats=%u "
                     "runs=%u loop_max_us=%u period_max_us=%u long_passes=%u quiet_stalls=%u",
             (unsigned)f.used_bytes(), (unsigned)f.capacity(), (unsigned)f.blocks(), (unsigned)f.dropped_blocks(),
             (unsigned)f.records(), (unsigned)f.skipped(), (unsigned)recorder_.runs_total(), (unsigned)m.loop_max_us,
             (unsigned)m.loop_period_max_us, (unsigned)watch_.long_passes(), (unsigned)watch_.quiet_stalls());
      return;
    }
    case 8: {
      if (saver_ == nullptr) {
        format(out, n, "card: none");
        return;
      }
      kilo_host_rec_status_t st;
      mem_zero(&st, sizeof st);
      saver_->fill_status(st);
      static const char* const kState[] = {"none", "off", "idle", "saving", "backoff", "behind"};
      char slowest[40];  // the slowest card call's name, one token
      uint32_t k = 0;
      for (const char* c = saver_->write_max_what(); *c != 0 && k + 1 < sizeof slowest; c++) slowest[k++] = *c == ' ' ? '_' : *c;
      slowest[k] = 0;
      format(out, n, "card: state=%s save_on=%u boot=%u saved_seq=%u unsaved=%u bytes=%u files=%u writes=%u "
                     "write_max_us=%u write_max_what=%s slow=%u errors=%u troubles=%u unsaved_max_s=%u",
             st.card_state < 6 ? kState[st.card_state] : "?", (unsigned)st.save_on, (unsigned)saver_->boot(),
             (unsigned)st.saved_seq, (unsigned)st.unsaved_bytes, (unsigned)st.card_bytes, (unsigned)st.card_files,
             (unsigned)st.writes, (unsigned)st.write_max_us, k != 0 ? slowest : "-", (unsigned)st.slow_writes,
             (unsigned)st.card_errors, (unsigned)saver_->troubles(), (unsigned)saver_->behind_max_s());
      return;
    }
    case 9:
      guard_.metrics_line(out, n);
      return;
    case 10:
      alive_.metrics_line(out, n);
      return;
    default:
      if (i < 11 + power::Sleep::kMetricLines) sleep_.metric_line(i - 11, out, n);  // power, power_hw, battery, power_segments
      else if (i == 11 + power::Sleep::kMetricLines) sound_.metrics_line(out, n);
      else if (i == 12 + power::Sleep::kMetricLines) {
        // the state estimate (how often each state was entered), then the intents
        const intent::Estimate& e = estimator_.estimate();
        len = format(out, n, "state: now=%s confidence=%u changes=%u", intent::state_name(e.state),
                     (unsigned)e.confidence, (unsigned)estimator_.changes());
        for (int k = 0; k < intent::kStates; k++)
          if (state_entered_[k] != 0 && len < n)
            len += format(out + len, n - len, " %s=%u", intent::state_name((intent::State)k),
                          (unsigned)state_entered_[k]);
      } else if (i == 13 + power::Sleep::kMetricLines) {
        const intent::Intent::Counters& c = intent_.counters();
        format(out, n,
               "intents: asked=%u reached=%u gave_up=%u cancelled=%u moves=%u body_postures=%u failed_steps=%u "
               "get_ups=%u automatic=%u left_limp=%u battery_refused=%u",
               (unsigned)c.asked, (unsigned)c.reached, (unsigned)c.gave_up,
               (unsigned)c.cancelled, (unsigned)c.moves, (unsigned)c.postures, (unsigned)c.failed_steps,
               (unsigned)c.rightings, (unsigned)auto_rightings_, (unsigned)c.left_limp, (unsigned)c.battery_refused);
      } else if (i == 14 + power::Sleep::kMetricLines) {
        // who made the card calls: a save's run on the card's own core (core=); the loop made the rest itself
        // (the scan, read-backs, deletes, the bench; loop=) and waited for each, at most loop_max_us
        if (saver_ == nullptr) format(out, n, "card_calls: none");
        else
          format(out, n, "card_calls: core=%u loop=%u loop_max_us=%u", (unsigned)saver_->core_calls(),
                 (unsigned)saver_->loop_calls(), (unsigned)saver_->loop_max_us());
      }
      return;
  }
}

// ---- the distance guard ---------------------------------------------------------------------

// The SET_HEAD goal's pan (field 2) or tilt (field 4), degrees; 0 when not held.
// Where the head's tilt is now (degrees, + nose up): a trick's (the last key the player sent that holds it),
// else the SET_HEAD hold, else the posture's own (SIT -20, REST -80: spec [[postures]]).
double Mind::head_tilt_now() const {
  double d = 0;
  if (player_.busy() && player_.head_tilt(&d)) return d;
  const Goal* h = const_cast<SerialLink&>(link_).goal(KILO_MSG_SET_HEAD);
  if (h != nullptr && h->payload[1] == KILO_HEAD_MODE_HOLD) {
    int16_t v = (int16_t)(h->payload[4] | (h->payload[5] << 8));
    if (v != KILO_HEAD_NOT_HELD) return from_a16((double)v);
  }
  const Goal* g = const_cast<SerialLink&>(link_).goal(KILO_MSG_SET_POSTURE);
  engine::Joints j;
  if (g != nullptr && engine::posture_joints(g->payload[1], &j)) return (double)j.a[1];
  return 0;
}

double Mind::head_held(int field) const {
  const Goal* g = const_cast<SerialLink&>(link_).goal(KILO_MSG_SET_HEAD);
  if (g == nullptr || g->payload[1] != KILO_HEAD_MODE_HOLD) return 0;
  int16_t v = (int16_t)(g->payload[field] | (g->payload[field + 1] << 8));
  return v == KILO_HEAD_NOT_HELD ? 0 : from_a16((double)v);
}

// Lying with the head down: the REST or LIMP posture asked (A7, light sleep) and no walk, or the
// body LIMP by itself. The ultrasonic reads the floor then (54-63 mm).
bool Mind::lying(const kilo_telemetry_t& t) const {
  if (t.mode == KILO_MODE_LIMP) return true;
  const Goal* g = const_cast<SerialLink&>(link_).goal(KILO_MSG_SET_POSTURE);
  if (g == nullptr || g->len < 2 || walker_.active()) return false;
  return g->payload[1] == KILO_POSTURE_REST || g->payload[1] == KILO_POSTURE_LIMP;
}

// Lying in REST with the servos powered, for light sleep's idle count (power/sleep.h): the body IDLE
// with its servos on, no walk or trick (no POSE stream), no feet it balances on (TELEMETRY support 0: the body
// reports all four feet in SIT, STAND and STANCE, none in REST, LIMP, CALIB and ZERO), and no other
// posture asked. After a mind restart there is no goal on record (the body kept the REST its watchdog
// took, or the last one asked): then TELEMETRY alone must say it. support 0 is also the body's pose
// held after a warm reboot (standing, perhaps) and the calibration postures CALIB and ZERO, so with
// no goal the ultrasonic must also have read the floor under his nose (55-63 mm lying)
// within the last 2 s (a missed echo does not count against it).
bool Mind::lying_rest() {
  constexpr uint16_t kFloorMinMm = 40, kFloorMaxMm = 90;
  constexpr uint64_t kFloorFreshUs = 2000000;
  const BodyState& b = link_.state();
  uint64_t now = clock_.now_us();
  if (!b.has_telemetry || !link_.connected()) return false;
  const kilo_telemetry_t& t = b.telemetry;
  if (t.dist_mm >= kFloorMinMm && t.dist_mm <= kFloorMaxMm) {
    floor_seen_ = true;
    floor_seen_us_ = now;
  }
  if (walker_.active() || player_.busy()) return false;
  if (t.mode != KILO_MODE_IDLE || !(t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) ||
      (t.flags & KILO_TELEMETRY_FLAGS_STREAM) || t.support != 0)
    return false;
  const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
  if (g != nullptr && g->len >= 2) return g->payload[1] == KILO_POSTURE_REST;
  return floor_seen_ && now - floor_seen_us_ < kFloorFreshUs;
}

// A key that would walk forward now (remote.h): the gait keys from standing, out of a turn in place
// (the gait in use: straight forward) or while walking forward (backward they keep the direction);
// B7 from standing, out of a turn in place (straight forward) or
// while walking forward (B7 backward only slows the walk backward); and A6 / C6 while walking forward
// (a steer: the walk bends but stays forward). A6 / C6 from standing or backward are not, nor
// is B5 (slower forward, or backward).
bool Mind::forward_key(const remote::Key& key) const {
  engine::Direction d;
  const bool moving = remote_.direction(&d);
  const bool straight = remote_.heading() == remote::Heading::Straight;
  const bool b7 = key.kind == remote::Kind::Speed && str_eq(key.name, "faster");
  if (key.kind == remote::Kind::Gait || b7) return !moving || !straight || remote_.level() > 0;
  if (key.kind == remote::Kind::Turn) return moving && straight && remote_.level() > 0;
  return false;
}

// TRICK over the host channel: one of the original firmware's tricks, through the remote as a row 2-3 key
// (remote.h: made from the model, played, logged and recorded the same), the risky ones too.
const char* Mind::laptop_trick(const char* name) {
  if (!cfg_.remote) return "the remote is off in this build (the tricks go through it)";
  if (host_controls()) return "a laptop client holds the body";
  if (engine::find_skill(name) < 0) return "no such trick";
  if (!remote_.laptop_trick(name)) return "the remote's queue is full";
  recorder_.laptop_asked();
  return nullptr;
}

const char* Mind::change_refusal() {
  if (walker_.active()) return "a walk is running: stop it first";
  if (player_.busy()) return "a trick is playing";
  if (behaviour_active() && !host_controls()) return "the behaviour runner is on (B6 stops it)";
  return nullptr;
}

// Why the guard must not act now (guard.h GuardHost::not_now), or null. The alive layer's small
// sitting moves are not a trick here: the guard leans him back over them.
const char* Mind::not_now() {
  if (host_controls()) return "laptop";
  if (paused_) return "paused";
  if (sleep_.asleep()) return "asleep";
  if (measure_.active()) return "measuring";
  if (trick_playing()) return "trick";
  if (percepts_.picked_up()) return "picked-up";
  return nullptr;
}

// How Kilo is when the walker is idle: the posture asked (the alive layer's sitting moves are sitting).
guard::Still Mind::still() {
  if (walker_.active()) return guard::Still::None;
  const BodyState& b = link_.state();
  if (!b.has_telemetry) return guard::Still::None;
  if (player_.busy())  // the alive layer's small moves: he sits or stands still all the same
    return player_.trick() == &alive_.sit_trick()                             ? guard::Still::Sitting
           : player_.trick() == &alive_.stand_trick() && !player_.stopping() ? guard::Still::Standing
                                                                              : guard::Still::None;
  if (b.telemetry.mode != KILO_MODE_IDLE) return guard::Still::None;
  const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
  uint8_t posture = 0xFF;
  if (g != nullptr && g->len >= 2) posture = g->payload[1];
  else if (player_.trick() != nullptr && player_.result().state == tricks::PlayState::Done)
    posture = player_.trick()->end_posture;  // a trick cleared the goal: the body took its end posture
  else if (alive_.sitting() || sitting_variant_) posture = KILO_POSTURE_SIT;
  switch (posture) {
    case KILO_POSTURE_SIT: return guard::Still::Sitting;
    case KILO_POSTURE_STAND:
    case KILO_POSTURE_STANCE: return guard::Still::Standing;
    case KILO_POSTURE_REST:
    case KILO_POSTURE_LIMP: return guard::Still::Lying;
    default: return guard::Still::None;
  }
}

// BLUE while still: the head straight at it (the behaviour tree may look elsewhere again later).
void Mind::notice() {
  bool ok = client_look(link_, 0, 0);
  percepts_.notify_self_motion(seconds(this), kLookMoveS);
  logf(log_, LogLevel::Info, "guard: looks at it (the head ahead)%s", ok ? "" : ": refused");
}

// RED while sitting: the alive layer's lean back (a short trick on the legs, the head and the tail).
bool Mind::flinch() {
  percepts_.notify_self_motion(seconds(this), kTrickMoveS);
  if (player_.busy() && player_.trick() == &alive_.sit_trick()) {  // a sitting move under way: stopped, then the lean
    player_.stop();
    flinch_pending_ = true;
    logf(log_, LogLevel::Info, "guard: leans back (after the sitting move it stopped)");
    return true;
  }
  bool ok = alive_.flinch();
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "guard: leans back%s", ok ? "" : ": not played");
  return ok;
}

// Every posture the mind asks for (the remote's B6, A7, the guard's sit, a walk's STANCE) moves the
// body: the IMU percepts stay quiet over it, as for the behaviour runner's (Body::posture). Without it
// a sit (26 degrees nose up in half a second) read as Kilo picked up, and picked up the guard stays
// out of it until he is put down calm at his old attitude: blind through the walk that followed.
void Mind::posture_moves() {
  const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
  uint16_t now = g == nullptr || g->len < 4 ? 0xFFFFu : (uint16_t)(g->payload[1] | (g->payload[3] << 8));
  if (now == posture_seen_) return;
  posture_seen_ = now;
  if (now != 0xFFFFu) percepts_.notify_self_motion(seconds(this), kPostureMoveS);
}

// While the mind walks and the behaviour runner is off, the head looks straight ahead: the sensor is
// on it, and a head left tilted or turned by the runner's last look (SET_HEAD is held until changed)
// sends the beam at the floor or to the side, and the guard would not see what is ahead.
void Mind::head_for_walk() {
  if (!walker_.active() || behaviour_active() || host_controls()) {
    head_centred_ = false;
    return;
  }
  if (head_centred_) return;
  head_centred_ = true;
  double pan = head_held(2), tilt = head_held(4);
  if (pan == 0 && tilt == 0) return;
  bool ok = client_look(link_, 0, 0);
  logf(log_, LogLevel::Info, "head: straight ahead for the walk (it was held at pan %d tilt %d)%s", (int)pan,
       (int)tilt, ok ? "" : ": refused");
}

// A5 in the random mode while the tree naps, greets or startles: the asked trick gets him up. The tree is
// paused (paused()), he sits (or, standing, stays up without the balance flag, so the alive layer takes
// him), the asked tricks play, and the tree goes on from where it was, its posture asserted again (a nap
// lies down again). A safety choice of the tree (fallen, the battery) is never overridden: the asked trick
// waits and is dropped (behaviour/alive.h). Returns whether the alive layer may treat the tree as calm.
bool Mind::alive_wake(bool calm) {
  if (trick_wake_) {
    if (behaviour_active() && !host_controls() && alive_.trick_asked()) return true;
    trick_wake_ = false;  // the runner resumes afresh: its behaviour asserts its posture again
    logf(log_, LogLevel::Info, "random mode: the tricks asked for are over: the behaviour goes on");
    return calm;
  }
  const behaviour::Choice* c = runner_.record().choice;
  if (calm || c == nullptr || !alive_.trick_waiting() || !behaviour_active() || host_controls()) return calm;
  if (c->chosen != behaviour::kNap && c->chosen != behaviour::kGreet && c->chosen != behaviour::kStartle) return calm;
  trick_wake_ = true;
  // standing and staying so (not on his way down for a nap): he stays up; else he sits
  bool standing = estimator_.state() == intent::State::Standing &&
                  (!intent_.active() || intent_.goal() == intent::State::Standing);
  bool ok = posture(standing ? "stand" : "sit", -1, "random mode");
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "random mode: up for the trick asked for: the behaviour paused, %s%s",
       standing ? "standing" : "sitting", ok ? "" : " (refused)");
  return true;
}

// BLUE (after the stop) and RED (after backing off): sit, and the behaviour runner's sitting variant.
void Mind::sit_and_behave() {
  sitting_variant_ = true;
  if (behaviour_active()) {
    runner_.context().data.forget_goals();  // the tree re-asserts its posture, now as a sit
    bool ok = posture("sit", -1, "guard");
    logf(log_, LogLevel::Info, "guard: the behaviour runner goes on sitting%s", ok ? "" : " (SIT refused)");
    return;
  }
  const char* what = nullptr;
  bool ok = runner_hook_.start(&what);
  if (ok) posture("sit", -1, "guard");
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "guard: behaviour runner %s (sitting variant%s%s)",
       ok ? "started" : "not started", what != nullptr ? ": " : "", what != nullptr ? what : "");
}

// ---- the self-measurement, as the remote starts it (C5 twice) --------------------------------

const char* Mind::MeasureHookImpl::start() {
  uint16_t mv = 0;
  bool rested = m_.rested_mv(&mv);  // the battery at rest, as the tricks' refusal
  return m_.measure_.start(rested, mv);
}

// ---- the behaviour runner, as the remote starts and stops it --------------------------------

bool Mind::RunnerHook::start(const char** what) {
  Mind& m = m_;
  *what = nullptr;
  if (m.behaviour_active()) return true;
  if (m.runner_.poweroff_requested()) {
    *what = "the wind-down asked for poweroff";
    return false;
  }
  if (m.behaviour_on_) m.runner_.restart();  // stopped before (by the remote): a fresh run
  m.behaviour_on_ = true;
  m.runner_started_us_ = m.clock_.now_us();
  format(what_, sizeof what_, "seed %u, personality %s", (unsigned)m.cfg_.seed, personality(m.cfg_).name);
  *what = what_;  // in the remote's line (one line per key)
  return true;
}

void Mind::RunnerHook::stop() {
  m_.runner_.stop();
  m_.alive_.stop();
  m_.sitting_variant_ = false;
}

// A5 while the runner runs: one of the alive layer's tricks (behaviour/alive.h).
bool Mind::RunnerHook::trick(const char** what) {
  return m_.alive_.request_trick((double)m_.clock_.now_us() / 1e6, what);
}

// The trick A5 asked for, refused after it was taken: the key's refusal (its refused signal, Mind::signal_events).
const char* Mind::RunnerHook::trick_refused(bool* battery) { return m_.alive_.asked_refused(battery); }

// ---- the behaviour layer's body -------------------------------------------------------------

void Mind::Body::snapshot(behaviour::Snapshot& out) {
  const BodyState& s = m_.link_.state();
  out = behaviour::Snapshot();
  out.has_epoch = s.epoch != kNoEpoch;
  out.epoch = s.epoch;
  out.reboots = s.reboots;
  out.connected = s.connected;
  out.alive = s.alive(m_.clock_.now_us(), kBodyLostUs);
  out.mode = s.has_telemetry ? s.telemetry.mode : -1;
  out.fallen = s.fallen();
  out.moving = s.moving();
  out.has_battery = m_.rested_pct(&out.battery_pct);  // at rest: a walk's sag does not wind him down
  out.tired = m_.tired_;  // the eyes' orange (battery_step, before the runner's tick)
  out.has_dist = s.distance_mm(&out.dist_mm);
  out.has_approach = s.approach_mm_s(&out.approach_mm_s);
  for (int i = 0; i < m_.n_events_; i++) out.events[i] = m_.events_[i];
  out.n_events = m_.n_events_;
  out.event_count = m_.event_count_;
}

bool Mind::Body::posture(const char* name, int8_t balance) {
  m_.percepts_.notify_self_motion(seconds(&m_), kPostureMoveS);
  if (m_.sitting_variant_ && (str_eq(name, "stand") || str_eq(name, "balance") || str_eq(name, "stance"))) {
    logf(m_.log_, LogLevel::Info, "behaviour: posture %s: sit (the sitting variant)", name);
    name = "sit";
    balance = -1;
  }
  bool ok = m_.posture(name, balance, "behaviour");
  logf(m_.log_, ok ? LogLevel::Info : LogLevel::Warn, "behaviour: posture %s%s%s", name, balance == 1 ? " +balance" : "",
       ok ? "" : ": refused");
  return ok;
}

bool Mind::Body::set_balance(bool enable) {
  bool ok = client_set_balance(m_.link_, enable);
  logf(m_.log_, ok ? LogLevel::Info : LogLevel::Warn, "behaviour: balance %s%s", enable ? "on" : "off",
       ok ? "" : ": refused");
  return ok;
}

bool Mind::Body::look(double pan, double tilt) {
  m_.percepts_.notify_self_motion(seconds(&m_), kLookMoveS);
  return client_look(m_.link_, pan, tilt);
}

uint32_t Mind::Body::play(const char* trick) {
  // one of the original's (engine/skill.h): from where the state estimate has him (as a key's trick), else
  // the posture the tree holds; made a slice a pass
  uint8_t at = m_.posture_hook_.where();
  if (at != KILO_POSTURE_STAND && at != KILO_POSTURE_SIT) at = m_.sitting_variant_ ? KILO_POSTURE_SIT : KILO_POSTURE_STAND;
  engine::MoveAsk a;
  a.name = trick;
  a.who = engine::Asker::Behaviour;
  a.at = at;
  m_.maker_.release(ticket_);  // a trick asked before and not yet played: this one in its place
  ticket_ = m_.maker_.ask(a);
  if (m_.maker_.state(ticket_) == engine::PlanState::Failed) {
    logf(m_.log_, LogLevel::Warn, "behaviour: trick %s not played: %s", trick, m_.maker_.why(ticket_));
    m_.maker_.release(ticket_);
    ticket_ = 0;
    return 0;
  }
  m_.percepts_.notify_self_motion(seconds(&m_), kTrickMoveS);
  making_ = kMadeHandle | ++seq_;
  poll();
  return making_ != 0 ? making_ : made_for_;
}

void Mind::Body::poll() {
  if (making_ == 0) return;
  engine::PlanState s = m_.maker_.state(ticket_);
  if (s == engine::PlanState::Planning) return;
  uint32_t h = making_;
  making_ = 0;
  const engine::Made* made = m_.maker_.ready(ticket_);
  play_ = made != nullptr ? m_.player_.start(*made->trick) : 0;
  m_.maker_.release(ticket_);
  ticket_ = 0;
  if (play_ != 0) made_for_ = h;
  else failed_ = h;
}

behaviour::Status Mind::Body::play_status(uint32_t handle) {
  if (handle != 0 && handle == making_) return behaviour::Status::Running;
  if (handle != 0 && handle == failed_) return behaviour::Status::Failure;
  handle = real(handle);
  const tricks::PlayResult& r = m_.player_.result();
  if (r.play != handle) return behaviour::Status::Failure;  // another play took the player
  if (r.state == tricks::PlayState::Running) return behaviour::Status::Running;
  if (r.state == tricks::PlayState::Done && r.reason == tricks::kDone) return behaviour::Status::Success;
  return behaviour::Status::Failure;
}

void Mind::Body::play_cancel(uint32_t handle) {
  if (handle != 0 && handle == making_) {  // not made yet: never played
    making_ = 0;
    m_.maker_.release(ticket_);
    ticket_ = 0;
    return;
  }
  handle = real(handle);
  if (m_.player_.result().play == handle) m_.player_.cancel();
}

void Mind::Body::beep(const uint16_t (*)[2], int) { unsupported_beeps++; }  // the body has no beep from the mind: counted

void Mind::Body::provide(behaviour::BehaviourPercepts& p, double* startle) {
  // runner.py behaviour_percepts(): what Percepts knows, face false (no camera)
  const perception::Percepts& pc = m_.percepts_;
  p.face = false;
  p.pet = pc.pet();
  p.near = pc.near();
  p.approaching = pc.approaching();
  p.clear = pc.clear();
  p.tilted = pc.tilted();
  p.tap = pc.tap();
  p.picked_up = pc.picked_up();
  *startle = pc.startle() ? 1.0 : 0.0;
}

}  // namespace kilo
