#include "mind.h"
#include "vision/follow.h"
#include "proto/kilo_names.h"
#include "behaviour/library.h"
#include "link/names.h"
#include "remote/client.h"
#include "remote/keys.h"
#include "util/dmath.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {

namespace {

constexpr uint32_t kBodyLostUs = KILO_BODY_LOST_MS * 1000u;

const behaviour::Personality& personality(const MindConfig& c) {
  return c.personality != nullptr ? *c.personality : behaviour::kPersonality;
}

}  // namespace

Mind::Mind(Serial& serial, Clock& clock, Log& platform_log, Listener* listener, const MindConfig& cfg)
    : clock_(clock),
      cfg_(cfg),
      kilo_(cfg.battery_moves, cfg.numbers),
      log_(clock, &platform_log),
      link_(serial, clock, log_, LinkConfig(kilo_.body.numbers.loops.link)),
      listener_(listener),
      host_(listener != nullptr ? *listener : no_listener_, link_, clock, log_, log_, cfg.mind_build),
      loop_(clock, kilo_.body, loop_notes_),
      move_watch_(clock, loop_, &recorder_),
      walker_(link_, clock, log_, kilo_.body, kilo_.now.sensed, loop_, move_watch_),
      player_(link_, clock, log_, kilo_.body, kilo_.now.sensed.still, move_watch_),
      req_(link_, walker_, player_, kilo_.now.reading, kilo_.now.want, kilo_.now.owner, loop_, log_),
      body_(*this),
      runner_(body_, personality(cfg), log_, cfg.seed),
      runner_hook_(*this),
      remote_(link_, req_, clock, log_, kilo_.body.numbers),
      measure_(link_, req_, clock, log_, kilo_.body, kilo_.now.sensed.still),
      sweep_(kilo_.body.numbers, *this),
      measure_hook_(*this),
      intent_(link_, clock, log_, req_, kilo_.now.sensed.estimator, kilo_.body.numbers.loops.intent),
      posture_hook_(*this),
      host_posture_hook_(*this),
      righting_hook_(*this),
      sleep_(link_, req_, clock, log_, kilo_.now.battery, kilo_.body.numbers.loops.sleep),
      guard_(link_, req_, clock, kilo_.now.sensed, kilo_.body.numbers),
      alive_(link_, req_, log_, cfg.seed, personality(cfg)),
      sound_(clock, log_, cfg.seed, kilo_.body.numbers.loops.sound),
      chatter_(cfg.seed, kilo_.body.numbers.loops.sound),
      eyes_(kilo_.body.numbers.loops.eyes),
      eye_driver_(link_, kilo_.body.numbers.loops.eyes),
      recorder_(clock, link_),
      reading_(link_, clock, log_, kilo_.body.numbers.loops.feed) {
  sleep_.set_enabled(cfg.light_sleep);
  guard_.set_battery(&kilo_.now.battery);
  link_.set_listener(this);
  link_.set_frame_tap(this);
  link_.set_quiet_log(&log_.status());  // a held IR key's repeats: not into the ring unless a laptop reads it
  req_.set_battery(&kilo_.now.battery, &cfg_.battery_moves);
  req_.set_events(&recorder_);
  req_.set_head_rate([](void* mind) { return static_cast<Mind*>(mind)->look_dps(); }, this);
  limits::Evidence shown = cfg_.limits;
  shown.rule = limits::rule_of(kilo_.body.numbers);
  player_.set_evidence(shown);
  req_.set_intent(&intent_);
  req_.set_alive(&alive_);
  req_.set_measure(&measure_);
  req_.set_posture(&kilo_.now.sensed, &kilo_.now.asked, &kilo_.now.sent);
  remote_.set_behaviour(&runner_hook_);
  remote_.set_events(&recorder_);
  runner_.set_events(&recorder_);
  alive_.set_events(&recorder_);
  reading_.set_events(&recorder_);
  remote_.set_trick_notes(this);
  remote_.set_measure(&measure_hook_);
  measure_.set_observer(this);
  intent_.set_host(this);
  remote_.set_posture_hook(&posture_hook_);  // B6, A7: be(STANDING), be(RESTING)
  host_.set_posture_hook(&host_posture_hook_);  // the laptop's POSTURE: the same
  remote_.set_righting(&righting_hook_);
  remote_.set_want(&kilo_.now.want);  // the wish: the keys' and the laptop's, recorded on every change
  kilo_.now.want.set_events(&recorder_);
  recorder_.set_metrics(&metrics_);
  host_.attach_metrics(*this);
  host_.attach_guard(guard_);
  host_.attach_change_gate(*this);
  host_.attach_battery(kilo_.now.battery);
  guard_.set_host(this);
  guard_.set_enabled(cfg.guard);
  sound_.set_sounds(cfg.sounds, cfg.sound_count);
  sound_.set_output(cfg.sound_output);
  sound_.set_host(this);
  sound_.set_enabled(cfg.sound);
  host_.attach_sound(sound_);
  host_.attach_tricks(*this);
  if (cfg.random != nullptr) host_.set_keys(cfg.authorized_keys, cfg.authorized_key_count, *cfg.random);
  runner_.set_clock(seconds, this);
  runner_.set_percept_source(&body_);
  runner_.set_paused(paused, this);
}

void Mind::attach_recorder(uint8_t* storage, uint32_t bytes) {
  recorder_.attach(storage, bytes, cfg_.mind_build, log_.start_us());
  if (!recorder_.attached()) {
    logf(log_, LogLevel::Warn, "flight recorder: %u bytes is too small: nothing is recorded", (unsigned)bytes);
    return;
  }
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
  saver.set_map(&map_keeper_);
  host_.attach_saver(saver);
}

// ---- the map's file: the estimator's worker has the bytes, the saver the card ----

uint8_t* Mind::MapKeeper::map_room(uint32_t* most) {
  *most = map::kFileMost;
  return m_.map_ != nullptr && (!asked_ || (late_ && !late_read_)) ? m_.map_->file_room() : nullptr;
}

// A card that came after he began without one (MAP_FILE NO_CARD): its map is read after all, once the worker has let go of
// the bytes the file is read into.
bool Mind::MapKeeper::map_wait() {
  if (m_.map_ == nullptr || !asked_ || late_read_ || m_.map_->began() != KILO_MAP_FILE_EVENT_NO_CARD) return false;
  late_ = true;
  return !m_.map_->hold_file();
}

// The card's file is read (n 0: it has none): he begins with it, if it is one he loads. Read late, he begins anew with it.
// unread: the card has one and did not open it or read it whole. He begins with none, and it goes the one way of every
// file he does not load: said as not whole (MAP_FILE DAMAGED) and set aside (look()), never saved over unread.
void Mind::MapKeeper::map_read(uint32_t n, bool unread) {
  if (m_.map_ == nullptr) return;
  const uint8_t none = unread ? KILO_MAP_FILE_EVENT_DAMAGED : KILO_MAP_FILE_EVENT_NONE;
  if (unread) n = 0;
  if (!asked_) {
    asked_ = true;
    if (m_.map_->failed()) {  // (its core stopped before the file came: the file had no part in that, and stays)
      judged_ = true;
      return;
    }
    read_ = n;
    m_.map_->begin(m_.map_->file_room(), n, none);
  } else if (late_ && !late_read_) {
    late_read_ = true, judged_ = false;
    read_ = n;
    m_.map_->begin_late(n, none);
  }
}

void Mind::MapKeeper::no_card() {
  if (m_.map_ == nullptr || asked_) return;
  asked_ = true;
  m_.map_->begin(nullptr, 0, KILO_MAP_FILE_EVENT_NO_CARD);
}

// The one word on the file is the worker's: it has read all of it (a file whole by its header may still say what cannot be).
// One he does not load is set aside. (With no card there is none to set aside: one that comes later is read then, map_wait().)
void Mind::MapKeeper::look() {
  if (judged_ || m_.map_ == nullptr) return;
  if (m_.map_->began() == 0xFF) {
    // Its core stopped, or its turn did not end (stream/worker.h look()), before it said how he begins: nobody waits for
    // that word. The file it had in its hands is set aside, so that the next start is not the same again.
    if (!asked_ || !m_.map_->failed()) return;
    judged_ = true;
    if (read_ == 0) return;
    file_ = File::Aside, file_failed_ = true;
    const map::Stored s = map::stored(m_.map_->file_room(), read_);
    const kilo_rec_map_file_t r = {KILO_MAP_FILE_EVENT_LOAD_FAILED, s.version, s.keys, s.landmarks, read_, s.crc};
    m_.recorder_.typed(KILO_WALK_RECORD_MAP_FILE, &r, sizeof r);
    return;
  }
  judged_ = true;
  const uint8_t event = m_.map_->began();
  if (event != KILO_MAP_FILE_EVENT_LOADED && event != KILO_MAP_FILE_EVENT_NONE && event != KILO_MAP_FILE_EVENT_NO_CARD && file_ == File::Keep) file_ = File::Aside;
}

void Mind::MapKeeper::forget() {
  m_.map_->clear();
  // One packed and not yet on the card is of the map he forgets. One on its way there stays as it is until the card is done
  // with it: the worker packs no other into the same bytes meanwhile, and what is saved then is not said of the next.
  if (m_.saver_ != nullptr && m_.saver_->map_saving()) forgotten_ = true;
  else m_.map_->saved();
  file_ = File::Remove;
}

const uint8_t* Mind::MapKeeper::map_to_save(uint32_t* n) {
  *n = 0;
  return judged_ && file_ == File::Keep ? m_.map_->to_save(n) : nullptr;
}

void Mind::MapKeeper::map_saved(bool ok) {
  uint32_t n = 0;
  const uint8_t* file = m_.map_ != nullptr ? m_.map_->to_save(&n) : nullptr;
  if (file == nullptr) return;
  if (forgotten_) {
    forgotten_ = false;
    m_.map_->saved();
    return;
  }
  const map::Stored s = map::stored(file, n);
  const kilo_rec_map_file_t r = {(uint8_t)(ok ? KILO_MAP_FILE_EVENT_SAVED : KILO_MAP_FILE_EVENT_SAVE_FAILED), s.version, s.keys, s.landmarks, n, s.crc};
  m_.recorder_.typed(KILO_WALK_RECORD_MAP_FILE, &r, sizeof r);
  if (!ok) {
    failed_++;
    return;  // (it stays to be saved: the saver tries again)
  }
  saved_bytes_ = n;
  m_.map_->saved();
}

kilo_host_map_status_t Mind::map_asked(uint8_t mode) {
  kilo_host_map_status_t st = {};
  if (map_ == nullptr) return st;
  if (mode == 1) {
    map_keeper_.forget();
  } else if (mode == 2) {
    map_->save_now();
  }
  const map::Worker::Holds h = map_->holds();
  st.keys = h.keys, st.landmarks = h.landmarks;
  st.known = h.known, st.walkable = h.walkable, st.cell = (uint16_t)kilo_.body.numbers.loops.grid.cell_mm;
  st.flags = (uint8_t)(((kilo_.now.sight.failed & KILO_SIGHT_PART_PLACING) == 0 ? KILO_MAP_STATUS_RUNS : 0) | (h.begun ? KILO_MAP_STATUS_BEGUN : 0) | (h.lost ? KILO_MAP_STATUS_LOST : 0) | (h.adrift ? KILO_MAP_STATUS_ADRIFT : 0));
  st.began = map_->began() != 0xFF ? map_->began() : (uint8_t)(map_keeper_.file_failed_ ? KILO_MAP_FILE_EVENT_LOAD_FAILED : KILO_MAP_FILE_EVENT_NONE);
  st.saved_bytes = map_keeper_.saved_bytes_;
  st.saves = saver_ != nullptr ? (uint16_t)saver_->map_saves() : 0, st.failed = map_keeper_.failed_;
  return st;
}

void Mind::attach_camera(camera::Camera& c) {
  camera_ = &c;
  host_.attach_camera(c, kilo_.now.camera);
}

// Behaviour's mode of who has the body (Kilo::now.owner).
void Mind::behaviour_mode(uint8_t asker) { req_.mode(KILO_ACTIVITY_BEHAVIOUR, behaviour_active(), asker); }

double Mind::look_dps() const {
  // While sight is in use, as fast as the light his pictures need lets points be followed. Else what light there is has no
  // say in how he moves (in a dim room his head would take many seconds to come up, and the distance sensor is on it): the
  // same calm rate always, a look's in a lit room.
  const auto& loops = kilo_.body.numbers.loops;
  const uint32_t gathered = kilo_.now.sight.in_use() && exposed_ != nullptr ? exposed_->gathered_us() : 0;
  return d_min(KILO_HEAD_SPEED_DPS, loops.explore.look_blur_share * vision::follow_dps(kilo_.body, gathered != 0 ? gathered : (uint32_t)(loops.light.turn_least_ms * 1000)));
}

void Mind::attach_vision(vision::Worker& v, bool own_core) {
  vision_ = &v;
  exposed_ = &v;
  vision_own_core_ = own_core;
  v.hands_to(map_);
  req_.set_look([](void* mind, bool on, bool session, const char** why) -> uint8_t {
    Mind& m = *static_cast<Mind*>(mind);
    if (on && (m.kilo_.now.sight.failed & KILO_SIGHT_PART_SEEING) != 0) {
      *why = "sight's core has failed: nothing looks at a picture before the next start";
      return KILO_KEY_REASON_CORE_FAILED;
    }
    if (on && m.kilo_.now.camera.now().state != KILO_CAMERA_STATE_CAPTURING) {
      *why = "the camera sends no pictures";
      return KILO_KEY_REASON_OTHER;
    }
    const uint8_t who = session ? KILO_SIGHT_USE_SESSION : KILO_SIGHT_USE_MODE;
    if (session) m.vision_->session(m.recorder_, on, m.clock_.now_us());
    m.sight_use((uint8_t)(on ? m.kilo_.now.sight.by | who : m.kilo_.now.sight.by & ~who), on ? KILO_SIGHT_SESSION_EVENT_BEGAN : KILO_SIGHT_SESSION_EVENT_ASKED);
    return KILO_KEY_REASON_NONE;
  }, this);
}

// Sight's core or the estimator's has failed (stream/worker.h): said once, and held in Kilo::now for whoever asks for it.
void Mind::sight_failed(stream::Worker& w, uint8_t part) {
  if (!w.look(clock_.now_us())) return;
  kilo_.now.sight.failed |= part;
  const kilo_rec_core_fault_t& f = w.fallen();
  recorder_.typed(KILO_WALK_RECORD_CORE_FAULT, &f, sizeof f);
}

// Who has sight in use now (state/kilo.h Sight): said when it changes, and sight's worker told.
void Mind::sight_use(uint8_t by, uint8_t why) {
  if (by == kilo_.now.sight.by) return;
  kilo_.now.sight.by = by;
  const kilo_rec_sight_use_t r = {by, why};
  recorder_.typed(KILO_WALK_RECORD_SIGHT_USE, &r, sizeof r);
  if (vision_ != nullptr) vision_->use(by != 0);
}

void Mind::attach_map(map::Worker& m, bool own_core) {
  map_ = &m;
  map_own_core_ = own_core;
  if (vision_ != nullptr) vision_->hands_to(&m);
}

void Mind::sight_heard(const cross::Sample& s, const state::Reading* r) {
  if (vision_ != nullptr) vision_->heard(s, r);
  if (map_ != nullptr) map_->heard(s, r);
}

kilo_host_sight_session_status_t Mind::sight_session(uint8_t mode) {
  kilo_host_sight_session_status_t st = {};
  if (mode != 2) st.why = req_.ask(request::Request::looking(request::Asker::Laptop, mode == 1)).reason;
  if (vision_ == nullptr) return st;
  st.on = vision_->in_session();
  st.left_s = (uint16_t)vision_->session_left_s(clock_.now_us());
  st.pictures = vision_->session_pictures();
  return st;
}

// The card saver's moment (record/saver.h). A save's calls run on the card's own core, moving or not, while
// no one else has the card (card_free: no kernel update, no body flash). A card call the loop makes itself
// (the mount, the scan, a laptop's read-back, a delete, the bench) stalls it (29-95 ms on the Pi), so those
// only in a quiet pass (safe): nothing streams to the body or moves, for card_quiet_ms.
record::Saver::Moment Mind::card_moment(uint64_t now) {
  const BodyState& b = link_.state();
  // Not before the body's first HELLO (or 3 s without one): the card's first call mounts it,
  // which stalls the loop (1.5 s on the Pi), and the HELLO's answer was lost in that stall.
  bool booting = !b.has_hello && now - started_us_ < link_.config().card_hello_us;
  const char* moves = kilo_.now.owner.card_busy();
  const char* busy = booting ? "waiting for the body's HELLO" : moves != nullptr ? moves : recorder_.in_run() ? "a run" : nullptr;
  if (busy != nullptr) unsafe_at_us_ = now;
  record::Saver::Moment m;
  m.safe = busy == nullptr && now - unsafe_at_us_ >= ms_to_us(waits().card_quiet_ms);
  m.taken = host_.updating() ? "a kernel update" : host_.flashing() ? "a body flash" : nullptr;
  m.card_free = m.taken == nullptr;
  m.limp = kilo_.now.owner.limp();
  m.busy = busy != nullptr ? busy : "settling after a move";
  return m;
}

void Mind::start() {
  started_us_ = clock_.now_us();
  next_stats_us_ = started_us_ + cfg_.stats_period_ms * 1000u;
  if (cfg_.balance) {  // balance on by default, held by nobody
    bool ok = client_set_balance(link_, kilo_.body, true);
    logf(log_, LogLevel::Info, "balance on by default (Kp %d/256)%s", (int)kilo_.body.balance.kp_q8,
         ok ? "" : ": refused");
  }
  if (cfg_.remote) logf(log_, LogLevel::Info, "IR remote on");
  logf(log_, LogLevel::Info,
       "state estimate on; stand, sit and rest are the engine's moves from the model");
  logf(log_, LogLevel::Info,
       "righting: lying still on a side or his back for %u s he gets up by himself (the engine's get-up, "
       "%d tries, then limp); B1 asks for it too",
       (unsigned)(righting().lie_ms / 1000), intent::Intent::kMaxRightings);
  logf(log_, LogLevel::Info,
       "distance guard %s (walking forward BLUE from %d mm, RED below %d mm; otherwise BLUE below %d, RED below %d)",
       guard_.enabled() ? "on" : "off", (int)kilo_.body.numbers.loops.range.ahead_min_mm,
       (int)kilo_.body.numbers.loops.range.near_mm, (int)kilo_.body.numbers.loops.range.stand_blue_mm,
       (int)kilo_.body.numbers.loops.range.stand_red_mm);
  {
    uint32_t ms = sound_.total_ms();
    if (sound_.count() == 0)
      logf(log_, LogLevel::Info, "sound: no sounds in this image%s", cfg_.sound_output == nullptr ? " (no output)" : "");
    else
      logf(log_, LogLevel::Info, "sound: %u sounds (%u.%u s) in the image, %s, volume %u",
           (unsigned)sound_.count(), (unsigned)(ms / 1000u), (unsigned)(ms / 100u % 10u), sound_.enabled() ? "on" : "off",
           (unsigned)sound_.volume());
  }
  link_.connect();
}

bool Mind::liveness(uint64_t now) {
  if (!behaviour_active()) return true;
  double last;
  bool ok;
  if (!runner_.last_tick(&last)) ok = now - runner_started_us_ < ms_to_us(waits().runner_start_ms);
  else ok = (double)now / 1e6 - last < (double)ms_to_us(waits().runner_stall_ms) / 1e6;
  if (ok != stamping_)
    logf(log_, LogLevel::Warn, ok ? "behaviour runner ticking again: stamping liveness"
                                  : "behaviour runner has not ticked for 1 s: no longer stamping the link's "
                                    "liveness (the body's watchdog takes over)");
  return ok;
}

// What the workers of sight made since the last pass goes into the recorder, and what is around him to whoever asks.
// Asleep or in maintenance sight rests: nothing is taken and nothing recorded. And no picture is recorded of him lying
// there: sight goes out of use when he goes limp, falls asleep or is put into maintenance. As he is put down (limp, or
// into maintenance) the map goes onto the card.
void Mind::sight_rules() {
  const state::Owner& o = kilo_.now.owner;
  const bool rests = o.maintenance() || o.asleep(), down = o.limp() || o.maintenance();
  if (vision_ != nullptr) sight_failed(*vision_, KILO_SIGHT_PART_SEEING);
  if (map_ != nullptr) sight_failed(*map_, KILO_SIGHT_PART_PLACING);
  // A core of sight's failed while he explores: the mode goes by what those cores make, so it ends (what it had him do is
  // stopped as a key stops it) and says why; he stands as he is and every key acts.
  if (kilo_.now.sight.failed != 0 && exploring()) {
    logf(log_, LogLevel::Warn, "exploring ended: a core of sight's has failed (CORE_FAULT says which and how)");
    explore(false, KILO_KEY_REASON_CORE_FAILED);
    runner_hook_.stop();
  }
  const uint8_t ends = (kilo_.now.sight.failed & KILO_SIGHT_PART_SEEING) != 0 ? KILO_SIGHT_SESSION_EVENT_FAILED : o.maintenance() ? KILO_SIGHT_SESSION_EVENT_MAINTENANCE : o.limp() ? KILO_SIGHT_SESSION_EVENT_LIMP
                       : o.asleep()    ? KILO_SIGHT_SESSION_EVENT_ASLEEP : 0;
  if (ends != 0 && kilo_.now.sight.in_use()) {
    if (vision_ != nullptr) vision_->session(recorder_, false, clock_.now_us(), ends);
    sight_use(0, ends);
  }
  // The exploring mode has sight in use whenever it may: asked of the request path as it begins, and again each time what he
  // is has changed since it was refused (C7 is pressed while he is limp after every start: he is asked for again once he is up).
  if (exploring() && (kilo_.now.sight.by & KILO_SIGHT_USE_MODE) == 0 && sight_state() != sight_asked_as_) {
    sight_asked_as_ = sight_state();
    sight_wanted(true);
  }
  if (rests != sight_rests_) {
    sight_rests_ = rests;
    if (vision_ != nullptr) vision_->close(rests);
    if (map_ != nullptr) map_->close(rests);
  }
  if (down && !was_down_ && map_ != nullptr) map_->save_now();
  was_down_ = down;
}

// What the request path's answer to "sight in use" hangs on, as one number that is never 0: asked again when it is another.
uint32_t Mind::sight_state() const {
  const state::Owner& o = kilo_.now.owner;
  return 1u | (uint32_t)o.limp() << 1 | (uint32_t)o.maintenance() << 2 | (uint32_t)o.asleep() << 3 | (uint32_t)kilo_.now.sight.failed << 4 |
         (uint32_t)kilo_.now.camera.now().state << 8;
}

// Whether something his steps do not explain moves him (state/reading.h OffFeet), from what he is and who has his body: said
// when it changes (OFF_FEET) and told to the estimator's core, for which where he is then no longer goes on from where he was.
void Mind::off_feet_now() {
  const state::Owner& o = kilo_.now.owner;
  // (a sit and the way back up keep his feet where they stand: a posture of his own, which does not move him)
  const intent::State is = still();
  if (o.posing_to(KILO_POSTURE_SIT) || is == intent::State::Sitting) sat_ = true;
  else if (!(o.posing_to(KILO_POSTURE_STAND) || o.small_move())) sat_ = false;
  const bool posed = sat_ && !o.getting_up() && (o.posing() || !o.trick());
  const uint8_t by = kilo_.now.sensed.down() ? KILO_OFF_FEET_FALL : percepts_.picked_up() ? KILO_OFF_FEET_HAND
                     : (o.trick() && !posed) || o.getting_up() ? KILO_OFF_FEET_PLAY : o.limp() ? KILO_OFF_FEET_LIMP : posed ? KILO_OFF_FEET_POSED : KILO_OFF_FEET_NONE;
  state::OffFeet& f = kilo_.now.off_feet;
  if (by == f.by) return;
  f.by = by;
  if (state::OffFeet::moves(by)) f.count++;
  const kilo_rec_off_feet_t r = {by};
  recorder_.typed(KILO_WALK_RECORD_OFF_FEET, &r, sizeof r);
  if (map_ != nullptr) map_->told(f);
}

const state::Footing* Mind::footing() const {
  return map::around_fresh(*kilo_.around, clock_.now_us(), kilo_.body.numbers) ? &kilo_.around->footing : nullptr;
}

// The guard's back-off: in the exploring mode only onto floor he knows from where he stands.
bool Mind::may_back(double mm) {
  if (!exploring()) return true;
  const state::Footing* floor = footing();
  return floor != nullptr && map::footing_ahead(kilo_.body.numbers, *floor, mm, true) >= mm;
}

// The beam has just been turned onto what it reads by a look of the exploring mode: his head's own move took it further
// than [loops.range] own_sweep_deg within the time an approach is judged over (perception/approach.h: past that the
// readings are of different things). He looked at it, it did not come.
bool Mind::looked_at() {
  const bool own = (req_.head_asked() && req_.head_asker() == KILO_REQUEST_ASKER_BEHAVIOUR) || alive_.moves_from() == intent::State::Standing;
  return exploring() && own &&
         kilo_.now.sensed.approach.beam_deg() > kilo_.body.numbers.loops.range.own_sweep_deg;
}

bool Mind::known_thing() {
  return exploring() && map::around_fresh(*kilo_.around, clock_.now_us(), kilo_.body.numbers) && !kilo_.around->here.lost && kilo_.around->range_known;
}

void Mind::sight_step() {
  sight_rules();
  if (vision_ != nullptr) {
    if (!vision_own_core_) vision_->step();
    vision_->record(recorder_, clock_.now_us(), saver_ != nullptr ? saver_->saved_seq() : 0,
                    saver_ != nullptr ? saver_->unfetched_pct() : 0);
    if ((kilo_.now.sight.by & KILO_SIGHT_USE_SESSION) != 0 && !vision_->in_session())  // (it had its time)
      sight_use((uint8_t)(kilo_.now.sight.by & ~KILO_SIGHT_USE_SESSION), KILO_SIGHT_SESSION_EVENT_TIME);
  }
  if (map_ != nullptr) {
    // (With a card, the saver says when it has read it. Scanned and not asked: the card's scan was over before this worker was there.)
    if (saver_ == nullptr || saver_->no_card()) map_keeper_.no_card();
    else if (saver_->scanned() && !saver_->map_due()) map_keeper_.map_read(0);
    map_keeper_.look();
    if (!map_own_core_) map_->step();
    off_feet_now();
    map_->record(recorder_, clock_.now_us());
    kilo_.around = &map_->around();
  } else {
    off_feet_now();  // (what moves him is his, whether or not anything of sight runs: the same record in every boot)
  }
  // (in maintenance and asleep nothing happens: the recorder keeps the board's streams less often, [loops.record])
  recorder_.quiet(kilo_.now.owner.maintenance() || kilo_.now.owner.asleep(), clock_.now_us());
  lap("the pictures into the recorder");
}

void Mind::poll() {
  uint64_t now = clock_.now_us();
  engine::begin_pass((uint32_t)waits().slice_steps);  // the planners' slice of this pass (engine/work.h)
  watch_.begin(now);
  stamping_ = liveness(now);
  if (stamping_) link_.mark_alive();
  else silent_why_ = KILO_SILENCE_WHY_RUNNER;
  if (listener_ != nullptr) host_.poll();
  lap("the laptop's channel");
  recorder_.poll(player_);  // runs end their post-rolls, also while the link is paused
  lap("the flight recorder");
  loop_ledger_.record(loop_notes_, recorder_, now);
  sight_step();  // the camera's worker does not stop for a flash either: what it notes is taken in every pass
  if (host_.link_paused()) {  // the flasher or an update has the UART: the link and everything on it pause
    paused_ = true;
    silent_why_ = host_.updating() ? KILO_SILENCE_WHY_UPDATE : KILO_SILENCE_WHY_FLASH;
    return;
  }
  if (paused_) {  // a walk cut off by the pause cannot resume: end it now that the UART is ours again
    paused_ = false;
    if (kilo_.now.owner.walking()) req_.abort_walk();
  }
  link_.poll();
  req_.board(link_.connected());
  if (link_.state().alive(clock_.now_us(), kBodyLostUs)) kilo_.now.lay = lying().lies();
  host_.collect();  // a relayed CAL or PARAM_*: the body's answer, before anyone else uses the command slot
  // a walk and the self-measurement set the board up through the one command slot
  reading_.poll(!kilo_.now.owner.walking() && !kilo_.now.owner.measuring());
  stats(now);
  lap("the link");
  walker_.poll();
  lap("the walker");
  measure_.poll();
  // the head's sweep goes on only while nothing else moves him (a small idle move aside: the neck's fit leaves its pictures out)
  const state::Owner& has = kilo_.now.owner;
  if (sweep_.on() && (has.trick() || has.walking() || has.posing() || has.measuring() || has.limp() || has.maintenance() || has.asleep())) sweep_.stop();
  sweep_.poll(now);
  lap("the self-measurement");
  player_.poll();
  lap("the trick player");
  req_.poll();  // a posture asked while a trick played is asked once it has ended
  intent_.poll();
  lap("the intent (a posture move worked out)");
  intent_.warm();
  lap("the posture moves worked out ahead");
  req_.maker().poll();  // the trick being made, a slice; then the stretch made ahead
  req_.foresee_board();
  player_.foresee_stops();
  lap("the maker (a trick made)");
  remote_.poll();  // (the keys only with cfg_.remote; the laptop's tricks and postures always)
  lap("the remote");
  if (clock_.now_us() - battery_at_us_ >= ms_to_us(waits().battery_every_ms)) judge_battery(kilo_.now.reading.count);
  if (kilo_.now.owner.getting_up() && !righting_on_) righting_began();
  body_.poll();  // a trick the tree asked for, made by the maker
  if (behaviour_on_) runner_.poll((double)clock_.now_us() / 1e6);
  behaviour_mode();
  lap("the behaviour runner");
  {
    const behaviour::Choice* c = runner_.record().choice;
    bool calm = c != nullptr && (c->chosen == behaviour::kIdle || c->chosen == behaviour::kExplore);
    calm = alive_wake(calm);
    ask_posture();  // what the runner asked this pass
    record_posture();
    behaviour::Alive::Mode mode = kilo_.now.owner.random() ? behaviour::Alive::Mode::Random
                                  : idle_standing()                     ? behaviour::Alive::Mode::Standing
                                                                        : behaviour::Alive::Mode::Off;
    // what was asked and where the estimate has him; a posture move, the get-up, a walk or a key's action
    // (a trick being made, a walk being stopped ...) has the body: the layer waits
    // While an act of the exploring mode is under way or due (behaviour/explore.h) the layer begins nothing: its small
    // moves come in the mode's pauses, and one that still plays when a pause ends plays to its end (the act waits for it).
    const state::Footing* floor = exploring() ? footing() : nullptr;
    alive_.set_exploring(exploring(), floor != nullptr && map::footing_about(kilo_.body.numbers, *floor) >= kilo_.body.numbers.loops.footing.trick_room_mm);
    alive_.poll((double)clock_.now_us() / 1e6, mode, kilo_.now.owner.alive_waits(), exploring() && runner_.context().data.acting, calm, head_held(2),
                head_held(4), kilo_.now.asked.now().posture, kilo_.now.sensed);
  }
  lap("the alive layer (a trick made)");
  supply_step(clock_.now_us());
  camera_step(clock_.now_us());
  head_for_walk();
  posture_moves();
  righting_step();
  blind_step();
  // something close while a standing move of the alive layer plays: the move gives way first (back to
  // standing over a few ticks), and the guard reacts to him standing still (still(): not while it stops). Not while it is
  // the move's own turn of the head that has the beam on it: nothing came close.
  if (guard_.zone() != guard::Zone::Green && !looked_at()) alive_.give_way();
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
  act.busy = kilo_.now.owner.sleep_busy();
  act.board_moving = kilo_.now.owner.board_moving();
  act.host_events = host_.stats().accepted + host_.stats().requests;
  act.host_clients = listener_ != nullptr ? host_.clients() : 0;
  act.maintenance = kilo_.now.owner.maintenance();
  act.host_holds = kilo_.now.owner.laptop() && !act.maintenance;  // (in maintenance nobody poses him)
  act.lying_rest = link_.connected() && kilo_.rest_held(clock_.now_us());
  sleep_.poll(act);
  if (const power::BatteryTrend& t = sleep_.trend(); t.ended() != stretches_said_) {
    stretches_said_ = t.ended();
    const kilo_rec_pack_stretch_t s = power::record(t.segment(0), t.segment(0).state == (uint8_t)power::State::Asleep);
    recorder_.typed(KILO_WALK_RECORD_PACK_STRETCH, &s, sizeof s);
  }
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
  if (watch_.worst_us() > held_us_) held_us_ = watch_.worst_us(), held_ = watch_.worst();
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

// ---- the camera -------------------------------------------------------------------------------

void Mind::camera_step(uint64_t now) {
  if (camera_ == nullptr || now < camera_next_us_) return;
  camera_next_us_ = now + ms_to_us(waits().camera_every_ms);
  camera::Counters c;
  camera_->counters(&c);
  camera::State& cam = kilo_.now.camera;
  bool was_failed = cam.now().state == KILO_CAMERA_STATE_FAILED;
  const uint32_t quiet_ms = (uint32_t)kilo_.body.numbers.loops.sight.quiet_ms;
  if (cam.step(camera_->found(), c, now, quiet_ms)) {
    const kilo_now_camera_t& n = cam.now();
    if (n.state == KILO_CAMERA_STATE_CAPTURING && !was_failed)
      logf(log_, LogLevel::Info, "camera: the first frame at %u.%03u s, %u ms after its start: %ux%u, seq %u",
           (unsigned)(c.first_us / 1000000u), (unsigned)(c.first_us / 1000u % 1000u),
           (unsigned)((c.first_us - c.started_us) / 1000u), (unsigned)n.width, (unsigned)n.height, (unsigned)c.seq);
    else if (n.state == KILO_CAMERA_STATE_CAPTURING)
      logf(log_, LogLevel::Info, "camera: frames again, seq %u", (unsigned)c.seq);
    else if (n.error == KILO_CAMERA_ERROR_NO_FRAMES)
      logf(log_, LogLevel::Warn,
           "camera: no whole frame for %u ms: %u whole, %u short (last %u B), %u dropped, %u interrupts, %u with "
           "errors, status 0x%x",
           (unsigned)quiet_ms, (unsigned)c.frames, (unsigned)c.short_frames, (unsigned)c.short_at,
           (unsigned)c.dropped, (unsigned)c.interrupts, (unsigned)c.rx_errors, (unsigned)c.rx_status);
    recorder_.camera(n);  // (absent, or not started: the platform's start said why in the log)
  }
  if (cam.now().state != KILO_CAMERA_STATE_CAPTURING) return;
  const uint32_t spoiled = c.dropped + c.short_frames + c.rx_errors;
  if (now < camera_counted_us_ && spoiled == camera_spoiled_) return;
  camera_counted_us_ = now + ms_to_us(waits().camera_say_ms);
  camera_spoiled_ = spoiled;
  const kilo_rec_camera_counters_t r = {c.seq,       c.frames,     c.dropped,    c.short_frames, c.short_at,
                                        c.rx_errors, c.rx_status, c.interrupts, c.isr_max_us,   c.hold_max_us};
  recorder_.typed(KILO_WALK_RECORD_CAMERA_COUNTERS, &r, sizeof r);
}

// ---- low battery ----------------------------------------------------------------------------

// The battery judged (the stage battery_now) and, when it changed, the log's line when tired comes or goes and
// the PACK_STATE record of what it is now. seq: the reading it is of.
void Mind::judge_battery(uint32_t seq) {
  battery_at_us_ = board_said_.at_us = clock_.now_us();
  loop_.run<streams::BatteryNow>(seq, 0, &kilo_.now.battery, kilo_.now.reading, board_said_);
  const kilo_rec_pack_state_t b = power::record(kilo_.now.battery.now());
  const power::BatteryMarks& marks = kilo_.now.battery.marks();
  if (battery_said_once_ && !power::differs(b, battery_said_)) return;
  const bool was = battery_said_.tired != 0;
  if (b.tired && !was) {
    if (b.rested_mv == 0 || b.rested_mv >= marks.tired_mv)
      logf(log_, LogLevel::Info, "battery: tired (the body's LOW_BATT mode): the eyes orange while the way is clear");
    else
      logf(log_, LogLevel::Info,
           "battery: tired (%u mV at rest, under %u: close to refusing moves, a key's move needs %u): the eyes "
           "orange while the way is clear",
           (unsigned)b.rested_mv, (unsigned)marks.tired_mv, (unsigned)marks.need_mv);
  } else if (!b.tired && was) {
    if (b.rested_mv != 0)
      logf(log_, LogLevel::Info, "battery: no longer tired (%u mV at rest, %u clears it)", (unsigned)b.rested_mv,
           (unsigned)marks.clear_mv);
    else
      logf(log_, LogLevel::Info, "battery: no longer tired (no battery reading: USB power?)");
  }
  recorder_.battery(b);
  battery_said_ = b;
  battery_said_once_ = true;
}

void Mind::judge_draw() {
  state::Now& now = kilo_.now;
  const power::PackExpected before = now.pack_expected;
  const power::PackResidual off = now.pack_residual;
  const uint32_t seq = now.reading.count;
  loop_.run<streams::PackExpect>(seq, 0, &now.pack_expected, now.reading, now.owner, prior_, now.sent, now.sensed, before, off);
  loop_.run<streams::PackResidual>(seq, 0, &now.pack_residual, now.reading, now.pack_expected);
  const power::PackExpected& e = now.pack_expected;
  if (!e.any) {
    draw_said_us_ = 0;
    return;
  }
  if (draw_said_us_ != 0 && e.load == draw_load_ &&
      e.at_us - draw_said_us_ < (uint64_t)kilo_.body.numbers.loops.battery.expect_every_ms * 1000)
    return;
  draw_said_us_ = e.at_us;
  draw_load_ = e.load;
  const kilo_rec_pack_expected_t x = power::expected_record(e);
  const kilo_rec_pack_residual_t r = power::residual_record(e, now.pack_residual);
  recorder_.typed(KILO_WALK_RECORD_PACK_EXPECTED, &x, sizeof x);
  recorder_.typed(KILO_WALK_RECORD_PACK_RESIDUAL, &r, sizeof r);
}

// The pack for a warning: "pack 6123 mV (filtered), 7012 mV at rest".
void Mind::pack_now(char* out, uint32_t n) {
  const power::Battery& bat = kilo_.now.battery;
  uint16_t rested = 0;
  if (bat.reading_mv() == 0)
    format(out, n, "no pack reading");
  else if (bat.rested_mv(&rested))
    format(out, n, "pack %u mV (filtered), %u mV at rest", (unsigned)bat.reading_mv(), (unsigned)rested);
  else
    format(out, n, "pack %u mV (filtered)", (unsigned)bat.reading_mv());
}

// The Pi's under-voltage flag, once a second (GET_THROTTLED: bit 0 under-voltage now, 1 the ARM's frequency
// capped, 2 throttled, 3 the soft temperature limit; bits 16..19 the same since boot). A now-bit coming on,
// or a since-boot bit with none now (it came and went between two looks), is a warning with the pack and
// what plays; the now-bits clearing is a line. The red power light on the Pi board goes out with bit 0.
void Mind::supply_step(uint64_t now) {
  if (now < throttled_next_us_) return;
  throttled_next_us_ = now + ms_to_us(waits().supply_every_ms);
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
  req_.what_plays(plays, sizeof plays, clock_.now_us());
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

// The alive layer's Standing mode (behaviour/alive.h): the runner off, nothing asked of him for
// [loops.alive] idle_stand_s (no key, no walk, no posture move, no trick but the layer's own moves, the remote
// idle, the guard only watching), no laptop holding the body, not measuring, awake. Whether he
// is standing is the layer's (the posture latched) and the state estimate's.
bool Mind::idle_standing() {
  uint64_t now = clock_.now_us();
  uint32_t keys = metrics_.keys + metrics_.key_repeats;
  bool busy = keys != idle_keys_ || kilo_.now.owner.idle_busy() ||
              guard_.action() != guard::Action::Watch || sleep_.state() != power::State::Awake ||
              guard_.zone() != guard::Zone::Green;
  idle_keys_ = keys;
  if (busy || idle_since_us_ == 0) idle_since_us_ = now;
  return now - idle_since_us_ >= (uint64_t)(kilo_.body.numbers.loops.alive.idle_stand_s * 1e6);
}

uint8_t Mind::say(const char* name, const char* why, bool always) {
  if (!always && (kilo_.now.owner.trick() || kilo_.now.owner.laptop())) return KILO_SOUND_RESULT_OK;  // quiet now: not asked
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
  if (kilo_.now.owner.random()) {
    if (alive_.sitting() || sitting_variant_) mode = sound::Chatter::Mode::Sitting;
    else if (alive_.standing()) mode = sound::Chatter::Mode::Standing;
  }
  const char* what = chatter_.poll((double)clock_.now_us() / 1e6, mode, kilo_.now.owner.trick() || sound_.busy());
  if (what != nullptr) say(what, "behaviour");
}

// ---- the signals: the eyes first, the sound if a speaker is connected ----

void Mind::signal(signals::Signal s, const char* why) {
  const char* sound = signals::signal_sound(s);
  const kilo_rec_signal_t r = {(uint8_t)(sound != nullptr ? 1 : 0)};
  recorder_.typed(KILO_WALK_RECORD_SIGNAL, &r, sizeof r, signals::signal_name(s), why);
  eyes_.show(s, clock_.now_us());
  if (sound != nullptr) say(sound, why, true);
}

// Ready, once: the body alive and no card flash check under way. The remote is polled on every pass
// from the first (cfg_.remote), so from here keys are acted on.
void Mind::ready_step() {
  if (ready_said_ || ready_held_) return;
  const BodyState& b = link_.state();
  if (!b.has_hello || b.proto_ok != 1 || !b.alive(clock_.now_us(), kBodyLostUs)) return;
  if (!kilo_.now.reading.settled) return;  // which way up he is is not known: a key's move would be refused
  ready_said_ = true;
  signal(signals::Signal::Ready, "ready");
}

// Once a pass: the remote's refused and failed keys, the end of a get-up, a run saved to the card. A get-up
// a wish asked before its move says nothing at its end: the move, or the wish's refused signal, follows.
void Mind::signal_events() {
  if (remote_.failures() != key_failures_seen_) {
    key_failures_seen_ = remote_.failures();
    if (remote_.battery_refusals() != key_battery_seen_) signal(signals::Signal::RefusedBattery, "key refused: battery");
    else signal(signals::Signal::Refused, "key refused");
    key_battery_seen_ = remote_.battery_refusals();
  }
  // (a posture's key is done when it is asked; waited for in vain while the attitude settles, it is refused after all)
  // (left limp it was told as it happened: intent_gave_up_down)
  if (const uint32_t n = intent_.counters().gave_up - intent_.counters().left_limp; n != gave_up_seen_) {
    gave_up_seen_ = n;
    if (!kilo_.now.reading.settled && !kilo_.now.want.pending()) signal(signals::Signal::Refused, "a posture given up: the attitude is not known yet");
  }
  if (righting_on_ && !kilo_.now.owner.posing()) {
    righting_on_ = false;
    if (righting_quiet_) righting_quiet_ = false;
    else if (intent_.reached()) signal(signals::Signal::Done, "righting done");
    else if (!gave_up_said_ && !righting_battery_ && intent_.counters().cancelled == righting_cancels_)
      signal(signals::Signal::Failed, "righting failed");  // (a key that stopped it: nothing; gave up: GaveUp;
                                                           // the battery: RefusedBattery, said already)
  }
}

// Maintenance, from the laptop: the mode first, so that nothing else is granted, then he is laid down as A7 lays him
// down, whatever he was doing (a get-up under way ends first); light sleep's part takes the servos off once he lies
// still (power/sleep.h). Down on a side or his back he is not got up for it: limp where he lies. Asked again while it
// is on, he is laid down again (A7 stopped him on the way). It is kept nowhere but here: a restart ends it, and who
// asks for one is told so (kilo reboot, kilo update). Over, he lies as he is: that spell is no fall (righting_step).
const char* Mind::maintenance(uint8_t mode, kilo_host_maintenance_status_t* st) {
  const state::Owner& o = kilo_.now.owner;
  const char* why = nullptr;
  if (mode == 1 && o.linkless()) return "the body is being flashed or the kernel updated";
  if (mode == 1) {
    if (!o.maintenance()) {
      maintenance_since_us_ = clock_.now_us();
      logf(log_, LogLevel::Info, "maintenance on: he lies down and goes limp; nothing may move him");
    }
    req_.mode(KILO_ACTIVITY_MAINTENANCE, true);
    if (kilo_.now.sensed.down_words() != nullptr && !o.getting_up()) {
      if (behaviour_active()) runner_hook_.stop();
      const request::Answer a = req_.posture(request::Asker::Laptop, "limp", -1, "maintenance");
      if (!a.accepted) why = a.detail;
    } else if (!o.limp()) {
      if (!remote_.laptop_posture("rest", -1)) why = req_.last().detail;
    }
  } else if (mode == 0 && o.maintenance()) {
    req_.mode(KILO_ACTIVITY_MAINTENANCE, false);
    logf(log_, LogLevel::Info, "maintenance off: he lies as he is until he is asked to move");
  }
  if (mode != 2) sight_rules();
  if (why != nullptr) logf(log_, LogLevel::Warn, "maintenance: he was not laid down: %s", why);
  ask_posture();  // what was just asked is asked now: the answer rests on it
  st->on = o.maintenance();
  st->limp = lying().limp;
  st->mover = o.mover();
  st->for_s = o.maintenance() ? (uint32_t)((clock_.now_us() - maintenance_since_us_) / 1000000u) : 0;
  st->why = maintenance_held();
  return nullptr;
}

// In maintenance with the servos on and nothing taking them off: why (enum key_reason); NONE: limp or on his way.
uint8_t Mind::maintenance_held() {
  const state::Owner& o = kilo_.now.owner;
  const state::Lying l = lying();
  if (!o.maintenance() || l.limp) return KILO_KEY_REASON_NONE;
  return l.why;
}

state::Lying Mind::lying() { return kilo_.lying(clock_.now_us(), link_.state().alive(clock_.now_us(), kBodyLostUs)); }

kilo_host_lying_t Mind::lie_down(bool down) {
  if (down && lying().how == KILO_LIES_NO) {
    remote_.laptop_posture("rest", -1);
    ask_posture();  // what was just asked is asked now: the answer rests on it
  }
  const state::Lying l = lying();
  const uint8_t why = l.how == KILO_LIES_NO ? l.why : l.how == KILO_LIES_LOST_UP ? (uint8_t)KILO_KEY_REASON_NO_BODY : (uint8_t)KILO_KEY_REASON_NONE;
  return {l.how, (uint8_t)(l.limp ? 1 : 0), kilo_.now.owner.mover(), why};
}

// The eyes: what the eye language says now, as SET_EYES (when the body has eyes).
void Mind::eyes_step() {
  uint64_t now = clock_.now_us();
  bool busy = kilo_.now.owner.measuring() || remote_.measure_pending() || (righting_on_ && kilo_.now.owner.getting_up());
  signals::State st = {guard_.eyes(), sleep_.asleep(), busy, kilo_.now.owner.maintenance(), kilo_.now.owner.limp(), exploring()};
  eye_driver_.poll(eyes_.look(st, now), guard_.eyes_driven(), now);
}

void Mind::measure_end(const kilo_rec_measure_end_t& e, const char* why) {
  recorder_.measure_end(e, why);
  if (!e.streamed) return;
  if (e.reason == KILO_MEASURE_END_DONE) signal(signals::Signal::Done, "measurement done");
  else if (e.reason != KILO_MEASURE_END_STOPPED) signal(signals::Signal::Failed, "measurement stopped itself");
}

void Mind::stats(uint64_t now) {
  const Request& r = link_.req();
  if (stats_asked_ && !(r.type == KILO_MSG_STATS_REQ && r.seq == stats_seq_ && r.state == RequestState::Waiting)) {
    stats_asked_ = false;
    if (r.type == KILO_MSG_STATS_REQ && r.seq == stats_seq_ && r.state == RequestState::Done &&
        r.reply_len == sizeof(kilo_stats_t)) {
      kilo_stats_t st;
      mem_copy(&st, r.reply, sizeof st);
      board_proto_.up_s = st.uptime_s;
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
        if (st.uptime_s > mind_s + (uint32_t)waits().body_ahead_s) {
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
  board_proto_.hello(hello.proto_minor);
  if (tap_ != nullptr) tap_->on_hello(hello, solicited);
}

// What was asked of his body (state/asked.h): the goal latched; a walk, a trick or the self-measurement moving
// him; else what he was left in.
void Mind::ask_posture() {
  const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
  const bool held = g != nullptr && g->len >= 4;
  const uint8_t goal[2] = {held ? g->payload[1] : (uint8_t)0, held ? g->payload[3] : (uint8_t)0};
  const state::Owner& o = kilo_.now.owner;
  kilo_.now.asked.ask(held ? goal : nullptr, o.walking() || o.measuring() || o.playing());
}

// His posture (what he is and what was asked) as a POSTURE record, whenever it changed.
void Mind::record_posture() {
  const kilo_now_posture_t p = state::posture_now(kilo_.now);
  if (posture_said_once_ && !state::differs(p, posture_said_)) return;
  recorder_.posture(p);
  posture_said_ = p;
  posture_said_once_ = true;
}

// Every TELEMETRY: the reading, what the estimate is told besides it (a PRIOR record when that changed, after
// the reading's own), and the stage state_estimate of them. A change of the estimate is a log line and a counter.
void Mind::sense(const kilo_telemetry_t& t) {
  state::Reading& r = kilo_.now.reading;
  r.heard_us = link_.state().telemetry_at_us;
  r.count++;
  r.t = t;
  loop_.run<streams::BoardClock>(r.count, 0, &board_clock_, r);
  cross::time_reading(board_clock_, &r);
  loop_.run<streams::Settle>(r.count, 0, &settle_, r, samples_, board_clock_, board_proto_);
  r.settled = settle_.settled;
  if (settle_.due) say_settled();
  move_watch_.believe(r.settled);
  kilo_.now.sent.on_reading(r);
  ask_posture();
  state::Prior p;
  p.asked = (uint8_t)kilo_.now.asked.now().cmd();
  p.lying = kilo_.lying(r.heard_us, true).laid_down ? 1 : 0;
  p.reserved = 0;
  p.ahead_mm = (uint16_t)d_iround(guard_.ahead_mm() * 16);
  if (r.count == 1 || p.asked != prior_.asked || p.lying != prior_.lying || p.ahead_mm != prior_.ahead_mm)
    recorder_.typed(KILO_WALK_RECORD_PRIOR, &p, sizeof p);
  prior_ = p;
  const state::Sensed& s = kilo_.now.sensed;
  const intent::State before = s.is();
  const uint8_t came = s.approach.state();
  const bool hourly = s.approach.hourly();
  loop_.run<streams::StateEstimate>(r.count, 0, &kilo_.now.sensed, r, p, kilo_.now.sent);
  const kilo_rec_still_t still = state::still_record(r, s);
  if (r.count == 1 || state::says_else(still, still_said_)) recorder_.typed(KILO_WALK_RECORD_STILL, &still, sizeof still);
  still_said_ = still;
  const kilo_rec_range_t range = state::range_record(r, s);
  if (r.count == 1 || state::says_else(range, range_said_)) recorder_.typed(KILO_WALK_RECORD_RANGE, &range, sizeof range);
  range_said_ = range;
  const kilo_rec_posture_error_t error = state::posture_error_record(r, s);
  if (r.count == 1 || state::moved(error, error_said_, kilo_.body.numbers.loops.posture.error_step_deg)) {
    recorder_.typed(KILO_WALK_RECORD_POSTURE_ERROR, &error, sizeof error);
    error_said_ = error;
  }
  const kilo_rec_board_down_t down = state::board_down_record(r, s);
  if (r.count == 1 || state::says_else(down, down_said_)) recorder_.typed(KILO_WALK_RECORD_BOARD_DOWN, &down, sizeof down);
  down_said_ = down;
  if (s.approach.state() != came || s.approach.hourly() != hourly) {
    const kilo_rec_approach_t a = state::approach_record(r, s);
    recorder_.typed(KILO_WALK_RECORD_APPROACH, &a, sizeof a);
  }
  if (s.is() != before) {
    if ((int)s.is() < intent::kStates) state_entered_[(int)s.is()]++;
  }
  record_posture();
  check_reading(r);
}

// The attitude is waited for, or believed from now on, or its sensor has failed. Taken without the accelerometer's word, the person beside him is
// told as for a key that cannot be done: something did not go as it should, he may stand crooked or be refused.
void Mind::say_settled() {
  const kilo_rec_settled_t& s = settle_.record;
  recorder_.typed(KILO_WALK_RECORD_SETTLED, &s, sizeof s);
  if (settle_.failed()) return sensor_failed();
  if (s.how == KILO_SETTLED_HOW_TAKEN) signal(signals::Signal::Refused, "the attitude was never confirmed");
}

// The board's motion sensor has failed: nothing can say whether he does what the model has, and the board neither balances
// nor feels a fall. What moves him is stopped the ordinary way, for the board plays its keys without a sensor too, and he
// is laid down (blind_step); the board starts its sensor again once he is limp. In the get-up there is no such way: it gives
// up, and he is limp. Lying, nothing moves.
void Mind::sensor_failed() {
  const state::Owner& o = kilo_.now.owner;
  static const char* const kWhy = "his motion sensor failed";
  constexpr uint8_t kReason = KILO_KEY_REASON_NO_SENSOR, kCause = KILO_STOP_CAUSE_NO_SENSOR;
  if (o.getting_up()) {  // (its own signal: left limp, he needs a hand)
    intent_.let_go(kWhy, kCause);
    return;
  }
  signal(signals::Signal::Refused, kWhy);
  if (o.posing() && !o.posing_to(KILO_POSTURE_REST)) req_.cancel_intent(kWhy, kReason, kCause);
  if (o.walking()) req_.halt_walk(kReason);
  blind_step();
}

// Off the floor with a motion sensor that has failed, whatever he was doing: he is laid down as A7 lays him down, the one
// move the request path still lets play (Requests::unbelieved); as it fails, and again once a pass while he is still up and
// nothing is laying him down (a key came between; what refused it has let go). Who holds him by a mode keeps him, and it is
// recorded once by whom: a laptop, until it lets go. So does the calibration pose, until
// he is asked out of it. In maintenance he is laid down
// already. If the way down cannot be made he is let go limp (Intent::give_up).
void Mind::blind_step() {
  const state::Owner& o = kilo_.now.owner;
  if (!kilo_.now.reading.failed() || (!lying().up && !o.random())) {
    blind_held_ = KILO_KEY_REASON_NONE;
    return;
  }
  if (o.posing() || o.maintenance()) return;
  const uint8_t held = req_.self_lie_down_held().reason;
  if (held == KILO_KEY_REASON_NONE) {
    remote_.lie_down();
  } else if (held != blind_held_) {
    if (o.playing()) req_.stop_play(tricks::TrickPlayer::kTrickStopTicks, KILO_STOP_CAUSE_NO_SENSOR);
    req_.be(request::Asker::Mind, intent::State::Resting, -1, "his motion sensor failed");  // (refused: its REQUEST says by whom)
  }
  blind_held_ = held;
}

// The mind is about to move him: what he feels meanwhile is his own doing (perception/touch.h).
void Mind::own_move(double seconds_long, uint8_t what) {
  own_move_.comes((double)clock_.now_us() / 1e6, seconds_long, what);
  const kilo_rec_own_move_t m = {(uint32_t)d_iround(seconds_long * 1000), what};
  recorder_.typed(KILO_WALK_RECORD_OWN_MOVE, &m, sizeof m);
}

void Mind::intent_moves() { own_move(touches().posture_move_s); }

void Mind::intent_gave_up_down() {
  gave_up_said_ = true;
  signal(signals::Signal::GaveUp, kilo_.now.owner.getting_up() ? "righting gave up" : "the way down could not be made");
}

// ---- righting ------------------------------------------------------------

// The body has no get-up of its own (protocol 3): after a fall its reflex holds him, lays him down and
// lets go; a righting move is a FALL_OK stream, which takes the joints from the reflex. The mind's own
// planned move on the one model: the intent "be standing" from a side or his back (intent/intent.h Right),
// the request path's get_up(), asked for a wish (B1, any move key or the laptop's stand while he is down:
// RightingHookImpl) or by righting_step() once he has lain still. Whoever asked, once it runs (once a pass):
// the eyes busy until it ends, then done or failed (signal_events), and this lying spell's get-up is used.
void Mind::righting_began() {
  righting_on_ = true;
  gave_up_said_ = false;
  righting_battery_ = false;
  righting_cancels_ = intent_.counters().cancelled;
  lie_spent_ = true;  // not again by itself until he is up
}

// The get-up for a wish: the guards a person's get-up keeps (get_up_held), then the request path's get_up().
// Not the automatic righting's once-a-spell limit: a person asks again.
request::Answer Mind::RightingHookImpl::start(request::Asker who, bool then, bool* wait) {
  request::Answer a;
  const char* held = m_.get_up_held(wait);
  if (held != nullptr) {
    a.reason = m_.kilo_.now.reading.failed() ? KILO_KEY_REASON_NO_SENSOR : KILO_KEY_REASON_FALLEN;
    a.detail = held;
    return a;
  }
  a = m_.req_.get_up(who, who == request::Asker::Laptop ? "laptop" : "remote");
  if (a.accepted) {
    m_.righting_began();
    m_.righting_quiet_ = then;
  }
  return a;
}

request::Answer Mind::RightingHookImpl::ran() {
  request::Answer a;
  a.accepted = m_.intent_.reached() && !m_.kilo_.now.sensed.down();
  if (a.accepted) return a;
  const char* down = m_.kilo_.now.sensed.down_words();
  a.reason = m_.righting_battery_ ? KILO_KEY_REASON_BATTERY : KILO_KEY_REASON_FALLEN;
  a.detail = m_.righting_battery_ ? "the battery refused the get-up"
             : !m_.intent_.reached() && m_.intent_.ended() != nullptr ? m_.intent_.ended()
             : down != nullptr ? down : "he is still down";
  return a;
}

// The battery for one get-up try (the request path's rule, Requests::battery_allows): refused, the eyes'
// orange flashes; the intent logs the numbers.
bool Mind::battery_allows(const char* move, char* why, uint32_t n) {
  if (req_.battery_allows(move, why, n)) return true;
  righting_battery_ = true;
  if (!righting_quiet_) signal(signals::Signal::RefusedBattery, "get-up refused: battery");  // (a wish's: its own)
  return false;
}

// The guards every get-up keeps, a person's as the automatic one's (righting_step): down on a side or his back
// (not on his end: no get-up from there; the fall reflex holding him is no bar, the get-up's FALL_OK stream
// takes the joints from it), the state estimate sure of it, and lying still as on a floor for lie_ms. Null when they let it; else why, and *wait whether they may yet
// (not still yet, not sure yet). Not down: null (the request path's get_up() says so).
const char* Mind::get_up_held(bool* wait) {
  const state::Sensed& is = kilo_.now.sensed;
  const intent::Estimate& e = is.estimator.estimate();
  *wait = false;
  if (!is.down()) return nullptr;
  if (kilo_.now.reading.failed()) return "his motion sensor has failed: nothing says how he lies";
  if (e.state == intent::State::OnEnd) return "he is on his end: there is no get-up from there";
  *wait = true;
  if (!intent::get_up_from(e.state) || lie_from_us_ == 0 ||
      !is.still.still(perception::Still::Floor) || !is.estimator.settled())
    return "not lying still (carried or held?)";
  if (is.board_has_him()) return "lying still, but his board has him (a low battery or a lost link)";
  if (e.confidence < righting().confidence_pct) return "the state estimate is not sure";
  if (lying_still_us() < ms_to_us(righting().lie_ms)) return "lying still, not long enough yet";
  *wait = false;
  return nullptr;
}

// How long he has lain on this side or his back as still as on a floor.
uint64_t Mind::lying_still_us() const {
  if (lie_from_us_ == 0) return 0;
  const uint64_t now = clock_.now_us(), lain = now - lie_from_us_;
  const uint64_t still = kilo_.now.sensed.still.for_us(perception::Still::Floor, now);
  return still < lain ? still : lain;
}

// Automatic righting, once a pass: fallen (Kilo::now.sensed fell) and down on a side or his back, settled, as still
// as on a floor for lie_ms, he gets up by himself with the same move as B1. Not: on his end (the
// get-up has no way from there), in the first boot_ms, with
// the state estimate unsure, while carried or held (not that still), during the self-measurement, while a
// laptop holds control, while anything else moves him, after this lying spell's get-up (tried, given up,
// refused for the battery, stopped by a key) or in one maintenance found him in, until he is up again or a person asks
// (A5 too: RunnerHook), before he is started, and where he has not fallen but was turned over limp or in the calibration pose
// (state/owner.h; the request path refuses both once a spell, LEFT_LYING).
// The battery is judged per try (the intent asks battery_allows). Why it waits is logged once a spell and on each change.
void Mind::righting_step() {
  uint64_t now = clock_.now_us();
  const state::Sensed& is = kilo_.now.sensed;
  const intent::Estimate& e = is.estimator.estimate();
  if (!is.down() || !intent::get_up_from(e.state)) {
    if (is.upright()) {
      lie_spent_ = lie_asked_ = false;  // up again: the next fall's get-up is his own again
      lie_held_ = nullptr;
    }
    lie_from_us_ = 0;
    return;
  }
  if (lie_from_us_ == 0) lie_from_us_ = now;
  if (kilo_.now.owner.maintenance()) lie_spent_ = true;  // put down by hand, whatever his servos did: no fall
  bool wait = false;
  const char* held = lie_spent_                               ? "this spell's get-up is over: B1 or any move key asks again"
                     : now - started_us_ < ms_to_us(righting().boot_ms)   ? "just after the start"
                     : settle_.unproven()                     ? "the accelerometer has not said the attitude is right: B1 or any move key asks"
                     : req_.self_get_up_held() != nullptr     ? req_.self_get_up_held()
                                                              : get_up_held(&wait);
  if (held != nullptr) {
    // (the spell's own get-up under way is not "over")
    bool quiet = held == lie_held_ || str_starts(held, "lying still") || (lie_spent_ && kilo_.now.owner.posing());
    if (quiet && lie_spent_ && kilo_.now.owner.posing()) return;  // said once it has ended, if he is still down
    if (!quiet) logf(log_, LogLevel::Info, "righting: he is %s, not by himself yet: %s", intent::state_name(e.state), held);
    lie_held_ = held;
    return;
  }
  request::Answer a = req_.get_up(request::Asker::Mind, "automatic", !is.fell && !lie_asked_);
  if (!a.accepted) {
    lie_spent_ = true;
    return;
  }
  logf(log_, LogLevel::Info, "righting: he has lain %s and still for %u ms: he gets up by himself (as B1)",
       intent::state_name(e.state), (unsigned)(lying_still_us() / 1000u));
  righting_began();
  auto_rightings_++;
}

void Mind::silence(uint64_t now) {
  const uint64_t was = said_to_board_us_, wait = ms_to_us(kilo_.body.numbers.params.wd_stop_ms);
  if (was != 0 && now - was > wait && link_.state().has_telemetry) {
    if (watch_.worst_us() > held_us_) held_us_ = watch_.worst_us(), held_ = watch_.worst();
    const kilo_rec_silence_t s = {silent_why_, (uint32_t)((now - was) / 1000u), (uint32_t)(held_us_ / 1000u)};
    recorder_.typed(KILO_WALK_RECORD_SILENCE, &s, sizeof s, held_);
  }
  said_to_board_us_ = now;
  silent_why_ = KILO_SILENCE_WHY_PASS;
  held_us_ = 0, held_ = "";
}

void Mind::on_frame(bool tx, uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len, uint64_t now) {
  if (tx) silence(now);
  if (tx) kilo_.now.sent.on_sent(now, type, payload, len, kilo_.now.reading);
  if (recorder_.attached()) recorder_.on_frame(tx, type, seq, payload, len, now);
  if (!tx) check_frame(type, payload, len);
  else if (state::Sent::takes(type)) {
    if (vision_ != nullptr) vision_->said(now, type, payload, len, kilo_.now.reading);
    if (map_ != nullptr) map_->said(now, type, payload, len, kilo_.now.reading);
  }
}

// ---- his sources held against each other (cross/checks.h) ------------------------------------------

void Mind::check_reading(const state::Reading& r) {
  if (board_clock_.due) {
    const kilo_rec_board_clock_t c = board_clock_.record();
    recorder_.typed(KILO_WALK_RECORD_BOARD_CLOCK, &c, sizeof c);
  }
  const cross::Sample s = cross::sample_of(r.t, board_clock_.clock.tick(), board_clock_.taken_us);
  samples_.add(s);
  sight_heard(s, &r);
  loop_.run<streams::TiltCheck>(r.count, 0, &tilt_, r, samples_, board_clock_);
  if (tilt_.gyro) recorder_.typed(KILO_WALK_RECORD_TILT_EXPECTED, &tilt_.expected, sizeof tilt_.expected);
  if (tilt_.any()) recorder_.typed(KILO_WALK_RECORD_TILT_RESIDUAL, &tilt_.residual, sizeof tilt_.residual);
}

// A frame of the board's that comes after the TELEMETRY of its tick.
void Mind::check_frame(uint8_t type, const uint8_t* payload, uint8_t len) {
  if (kilo_.now.reading.count == 0) return;
  if (type == KILO_MSG_IMU_RAW) {
    cross::Sample s[KILO_IMU_SAMPLES_MAX];
    const int n = cross::samples_of(kilo_.body.numbers, payload, len, board_clock_, s);
    for (int k = 0; k < n; k++) {
      samples_.add(s[k]);
      sight_heard(s[k]);
    }
    loop_.run<streams::Landing>(kilo_.now.reading.count, 0, &landing_, samples_, kilo_.now.sensed);
    if (landing_.due) recorder_.typed(KILO_WALK_RECORD_HARD_LANDING, &landing_.record, sizeof landing_.record);
  } else if (type == KILO_MSG_JOINTS && len == sizeof(kilo_joints_t)) {
    cross::Joints j;
    mem_copy(&j.m, payload, sizeof j.m);
    loop_.run<streams::JointsCheck>(kilo_.now.reading.count, 0, &joints_off_, j, kilo_.now.reading, kilo_.now.sent);
    if (!joints_off_.any) return;
    recorder_.typed(KILO_WALK_RECORD_JOINTS_EXPECTED, &joints_off_.expected, sizeof joints_off_.expected);
    recorder_.typed(KILO_WALK_RECORD_JOINTS_RESIDUAL, &joints_off_.residual, sizeof joints_off_.residual);
  }
}

void Mind::on_telemetry(const kilo_telemetry_t& t) {
  sense(t);
  player_.on_telemetry(kilo_.now.reading, board_clock_.clock);
  walker_.on_telemetry(kilo_.now.reading, board_clock_.clock);
  measure_.on_telemetry(kilo_.now.reading, board_clock_.clock);
  judge_battery(kilo_.now.reading.count);
  judge_draw();
  guard_.on_telemetry();
  feel();
  if (tap_ != nullptr) tap_->on_telemetry(t);
}

// What somebody does to him, and what he sees: the loop of touch (perception/touch.h, percepts.h).
void Mind::feel() {
  const state::Reading& r = kilo_.now.reading;
  const state::Sensed& s = kilo_.now.sensed;
  loop_.run<streams::TouchExpect>(r.count, 0, &touch_expected_, r, s, own_move_, percepts_);
  const kilo_rec_touch_expected_t e = touch_expected_.record(r.t.tick);
  if (r.count == 1 || state::says_else(e, touch_said_)) {
    recorder_.typed(KILO_WALK_RECORD_TOUCH_EXPECTED, &e, sizeof e);
    touch_said_ = e;
  }
  loop_.run<streams::TouchResidual>(r.count, 0, &touch_residual_, r, s, touch_expected_);
  if (touch_residual_.due) recorder_.typed(KILO_WALK_RECORD_TOUCH_RESIDUAL, &touch_residual_.second, sizeof touch_residual_.second);
  loop_.run<streams::Percepts>(r.count, 0, &percepts_, r, s, touch_expected_, touch_residual_);
  const perception::PerceptEvents& ev = percepts_.events();
  for (int i = 0; i < ev.n; i++) {
    const kilo_rec_percept_t p = percepts_.record(i, r.t.tick);
    recorder_.typed(KILO_WALK_RECORD_PERCEPT, &p, sizeof p);
    if (ev.e[i].kind == perception::Percept::Approaching && behaviour_active()) startle();
  }
}

void Mind::on_event(const kilo_event_t& e) {
  walker_.on_event(e);
  measure_.on_event(e);
  player_.on_event(e);
  kilo_.now.asked.on_event(e);  // what was asked when no posture goal is latched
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
  if (e.code == KILO_EVENT_LOW_BATTERY && e.arg >= KILO_BATTERY_LEVEL_CRITICAL) {
    board_said_.critical = true;
    judge_battery(kilo_.now.reading.count);
  }
  if (e.code == KILO_EVENT_IR_KEY) {
    const state::Owner& o = kilo_.now.owner;
    const remote::Key* k = remote::action_for((uint16_t)e.arg);
    const bool rest = k != nullptr && k->kind == remote::Kind::Posture && str_eq(k->name, "rest");
    sleep_.key((uint16_t)e.arg, cfg_.remote && (o.maintenance() ? rest && !o.linkless() : !o.laptop()));
  }
  if (e.code == KILO_EVENT_IR_KEY) ir_key(e);
  if (tap_ != nullptr) tap_->on_event(e);
}

void Mind::on_reboot(const kilo_hello_t* hello, const char* why) {
  metrics_.body_reboots++;
  // Not flashed, not asked for: the board lost its supply or hung (a brown-out keeps its RAM and reads as
  // WARM_UNEXPECTED, a deeper one as COLD). Its last reading and what played are the low pack's evidence.
  if (hello != nullptr && kilo_.now.battery.reading_mv() != 0 && (hello->reset_cause == KILO_RESET_CAUSE_COLD ||
                           hello->reset_cause == KILO_RESET_CAUSE_WARM_UNEXPECTED)) {
    char pack[64], plays[64];
    pack_now(pack, sizeof pack);
    req_.what_plays(plays, sizeof plays, clock_.now_us());
    logf(log_, LogLevel::Warn, "power: the board restarted under the Pi (reset %s): last %s; %s",
         reset_cause_name(hello->reset_cause), pack, plays);
  }
  reading_.restart();  // the body started again: its calibration, params and streams read again
  board_said_.critical = false;  // its own LOW_BATT and CRITICAL go
  board_said_.started_at = kilo_.now.reading.count;
  judge_battery(kilo_.now.reading.count);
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
    if (!remote::key_repeat(arg)) {  // (a repeat's EVENT is in the stream: ignored by rule)
      metrics_.keys_ignored++;
      recorder_.key_outcome(arg, "?", "", KILO_KEY_OUTCOME_IGNORED, KILO_KEY_REASON_NONE, "");
    }
    return;
  }
  for (int k = 0; k < remote::kKeys && k < 32; k++)
    if (&remote::kKeyTable[k] == key) metrics_.key_counts[k]++;
  remote_.key_seen(*key);  // C5's second press must follow C5 with no other key between (remote.h)
  const state::Owner& o = kilo_.now.owner;
  if (o.maintenance() && !o.linkless()) {  // A7 acts (on his way down it stops him); the remote refuses the rest
    recorder_.key_arrived(arg, key->grid, key->label);
    remote_.perform(*key, arg);
    return;
  }
  if (o.measuring() && !o.laptop()) {  // every key stops the self-measurement first (remote.h, C5 twice)
    metrics_.keys_acted++;
    recorder_.key_arrived(arg, key->grid, key->label);
    remote_.perform(*key, arg);
    return;
  }
  if (key->kind == remote::Kind::Ignore) {  // C1 (A1 unless switched on)
    recorder_.key_outcome(arg, key->grid, key->label, KILO_KEY_OUTCOME_NO_ACTION, KILO_KEY_REASON_NONE, "");
    metrics_.keys_no_action++;
    return;
  }
  // the laptop's side has the body (its controller, a flash, an update): refused, and the person beside him sees it;
  // but A7 stops him where he is whoever has him
  const bool rest = key->kind == remote::Kind::Posture && str_eq(key->name, "rest");
  if (o.laptop() && (o.linkless() || !rest)) {
    const char* who = state::Owner::words(o.linkless() ? o.holder() : (uint8_t)KILO_ACTIVITY_LAPTOP);
    recorder_.key_outcome(arg, key->grid, key->label, KILO_KEY_OUTCOME_REFUSED,
                          o.linkless() ? KILO_KEY_REASON_HELD : KILO_KEY_REASON_LAPTOP, who);
    metrics_.keys_laptop++;
    signal(signals::Signal::Refused, "key refused: the laptop has the body");
    return;
  }
  char guard_why[112];
  if (forward_key(*key) && guard_.refuses_forward(guard_why, sizeof guard_why)) {  // the distance guard: only the safe directions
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
  remote_.perform(*key, arg);  // the wish (a get-up under way goes on), or its refusal (the refused signal)
}

// ---- the session metrics (METRICS, kilo metrics --host; saved with the log) --------------

namespace {

void named(char* out, uint32_t n, size_t* len, const record::NamedCounts& c) {
  for (uint32_t i = 0; i < c.n(); i++) *len += format(out + *len, n - *len, " %s=%u", c.name(i), (unsigned)c.count(i));
  if (c.other() != 0) *len += format(out + *len, n - *len, " other=%u", (unsigned)c.other());
}

}  // namespace

// 0-10 the Mind's, then the power lines (11-14), then sound (15), the state and intents, the card calls, the stages: test_power and test_guard index them.
uint32_t Mind::metric_lines() { return 11 + power::Sleep::kMetricLines + 6; }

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
             (unsigned)m.events, (unsigned)m.body_reboots, (unsigned)kilo_.now.battery.reading_mv(),
             (unsigned)kilo_.now.battery.min_mv());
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
        const intent::Estimate& e = kilo_.now.sensed.estimator.estimate();
        len = format(out, n, "state: now=%s confidence=%u changes=%u", intent::state_name(e.state),
                     (unsigned)e.confidence, (unsigned)kilo_.now.sensed.estimator.changes());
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
      } else if (i == 15 + power::Sleep::kMetricLines) {
        // the control loop's: the slowest run of any, and each that went over its budget (TIMES has them all)
        uint8_t slowest = 0;
        uint32_t most = 0;
        for (uint8_t k = 0; k < streams::kStages; k++)
          if (streams::kLoop[k] && loop_ledger_.stage(k).max_us >= most) slowest = k, most = loop_ledger_.stage(k).max_us;
        len = format(out, n, "loop_stages: slowest=%s max_us=%u", kilo_stage_name(slowest), (unsigned)most);
        for (uint8_t k = 0; k < streams::kStages && len < n; k++) {
          const stream::Ledger::Stage& s = loop_ledger_.stage(k);
          if (!streams::kLoop[k] || s.over == 0) continue;
          len += format(out + len, n - len, " %s_over=%u", kilo_stage_name(k), (unsigned)s.over);
        }
      } else if (i == 16 + power::Sleep::kMetricLines) {
        // the pictures there was no room for; and the stages of sight, both its cores': each one's runs and the slowest, and
        // those over its budget and skipped
        if (vision_ == nullptr) {
          format(out, n, "stages: none");
          return;
        }
        len = format(out, n, "stages: frames=%u shed_raw=%u shed_half=%u shed_reduced=%u", (unsigned)vision_->ledger().frames(),
                     (unsigned)recorder_.shed(KILO_WALK_RECORD_RAW), (unsigned)recorder_.shed(KILO_WALK_RECORD_HALF),
                     (unsigned)recorder_.shed(KILO_WALK_RECORD_REDUCED));
        const stream::Worker* cores[] = {vision_, map_};
        for (uint8_t k = 0; k < streams::kStages; k++) {
          for (const stream::Worker* w : cores) {
            if (w == nullptr || len >= n) continue;
            const stream::Ledger::Stage& s = w->ledger().stage(k);
            if (s.runs + s.skipped == 0) continue;
            len += format(out + len, n - len, " %s=%u max_us=%u", kilo_stage_name(k), (unsigned)s.runs, (unsigned)s.max_us);
            if (s.over + s.skipped != 0 && len < n) len += format(out + len, n - len, " over=%u skipped=%u", (unsigned)s.over, (unsigned)s.skipped);
          }
        }
      }
      return;
  }
}

// ---- the distance guard ---------------------------------------------------------------------

// The SET_HEAD goal's pan (field 2) or tilt (field 4), degrees; 0 when not held. (Where the head is: Kilo::now.sent.)
double Mind::head_held(int field) const {
  const Goal* g = const_cast<SerialLink&>(link_).goal(KILO_MSG_SET_HEAD);
  if (g == nullptr || g->payload[1] != KILO_HEAD_MODE_HOLD) return 0;
  int16_t v = (int16_t)(g->payload[field] | (g->payload[field + 1] << 8));
  return v == KILO_HEAD_NOT_HELD ? 0 : from_a16((double)v);
}

// A key that would walk forward now (remote.h): the gait keys from standing, out of a turn in place
// (the gait in use: straight forward) or while walking forward (backward they keep the direction);
// B7 from standing, out of a turn in place (straight forward) or
// while walking forward (B7 backward only slows the walk backward); and A6 / C6 while walking forward
// (a steer: the walk bends but stays forward). A6 / C6 from standing or backward are not, nor is B5 (slower
// forward, or backward). A walk on its way counts as walking, but a gait key then is a new walk, forward.
bool Mind::forward_key(const remote::Key& key) const {
  engine::Direction d;
  const bool moving = remote_.direction(&d);
  const bool straight = remote_.heading() == remote::Heading::Straight;
  const bool b7 = key.kind == remote::Kind::Speed && str_eq(key.name, "faster");
  if (key.kind == remote::Kind::Gait && remote_.walk_coming()) return true;  // a new walk, forward
  if (key.kind == remote::Kind::Gait || b7) return !moving || !straight || remote_.level() > 0;
  if (key.kind == remote::Kind::Turn) return moving && straight && remote_.level() > 0;
  return false;
}

// TRICK over the host channel: any trick he has, through the remote as a trick key (remote.h: made from the model, played,
// logged and recorded the same).
bool Mind::sweep_look(const measure::SweepLook& look) {
  own_move(look.for_s);
  return req_.ask(request::Request::head(request::Asker::Measure, look.pan, look.tilt, look.dps)).accepted;
}

bool Mind::sweep_sight(bool on) { return req_.ask(request::Request::seeing(request::Asker::Measure, on)).accepted; }

// (`head_sweep` and `head_nod` are no tricks: the head's slow sweep and nod, measure/head_sweep.h, asked the same way so that no message is added for them)
const char* Mind::laptop_trick(const char* name) {
  const bool nod = str_eq(name, "head_nod");
  if (nod || str_eq(name, "head_sweep")) {
    if (kilo_.now.owner.maintenance()) return state::Owner::words(KILO_ACTIVITY_MAINTENANCE);
    if (kilo_.now.owner.limp() || kilo_.now.owner.asleep()) return "he is limp or asleep: the head is not held";
    if (kilo_.now.owner.trick() || kilo_.now.owner.walking() || kilo_.now.owner.posing() || kilo_.now.owner.measuring()) return "he is moving";
    if (kilo_.now.sight.by & KILO_SIGHT_USE_MODE) return "the exploring mode has his head: end it first";
    // (the nod is read against how high he stands: learn/floor.h)
    if (nod && kilo_.now.sensed.is() != intent::State::Standing) return "he does not stand: press B6 first";
    return sweep_.begin(clock_.now_us(), nod ? measure::Looks::Nod : measure::Looks::Sweep);
  }
  if (kilo_.now.owner.maintenance() && engine::find_trick(name) >= 0) {
    remote_.laptop_trick(name);  // recorded as refused
    return state::Owner::words(KILO_ACTIVITY_MAINTENANCE);
  }
  if (!cfg_.remote) return "the remote is off in this build (the tricks go through it)";
  if (kilo_.now.owner.laptop()) return "a laptop client holds the body";
  if (!remote_.laptop_trick(name)) return "no such trick";
  recorder_.laptop_asked();
  return nullptr;
}

const char* Mind::change_refusal() { return kilo_.now.owner.change_refusal(); }

// Why the guard must not act now (guard.h GuardHost::not_now), or null: who has the body
// (Kilo::now.owner; the alive layer's small sitting moves are not a trick here: the guard leans him back
// over them), or he is picked up.
const char* Mind::not_now() {
  if (const char* why = kilo_.now.owner.guard_not_now()) return why;
  if (percepts_.picked_up()) return "picked-up";
  return nullptr;
}

// How Kilo is when the walker is idle, by what he is (Kilo::now.sensed: the state estimate, so that held or
// pushed he is neither standing nor sitting); the alive layer's small moves (the estimate says MOVING over
// them) by the posture the layer moves from. A standing one gives way to something close (poll()): not standing
// still until it is over.
intent::State Mind::still() {
  if (kilo_.now.owner.walking()) return intent::State::Unknown;
  const BodyState& b = link_.state();
  if (!b.has_telemetry) return intent::State::Unknown;
  if (kilo_.now.owner.playing()) {  // the alive layer's small moves: he sits or stands still all the same
    const intent::State from = alive_.moves_from();
    return from == intent::State::Standing && guard_.zone() != guard::Zone::Green ? intent::State::Unknown : from;
  }
  if (b.telemetry.mode != KILO_MODE_IDLE) return intent::State::Unknown;
  const state::Sensed& s = kilo_.now.sensed;
  return s.upright() ? s.is() : intent::State::Unknown;
}

// BLUE while still: the head straight at it (the behaviour tree may look elsewhere again later).
void Mind::notice() {
  own_move(touches().look_move_s, KILO_OWN_MOVE_HEAD);
  req_.ask(request::Request::head(request::Asker::Guard, 0, 0));
}

// RED while sitting: the alive layer's lean back (a short trick on the legs, the head and the tail).
bool Mind::flinch() {
  own_move(touches().trick_move_s);
  return req_.lean_back(request::Asker::Guard);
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
  if (now != 0xFFFFu) own_move(touches().posture_move_s);
}

// While the mind walks and the behaviour runner is off, the head looks straight ahead: the sensor is
// on it, and a head left tilted or turned by the runner's last look (SET_HEAD is held until changed)
// sends the beam at the floor or to the side, and the guard would not see what is ahead.
void Mind::head_for_walk() {
  if (!kilo_.now.owner.walking() || kilo_.now.owner.behaviour() || kilo_.now.owner.laptop()) {
    head_centred_ = false;
    return;
  }
  if (head_centred_) return;
  head_centred_ = true;
  double pan = head_held(2), tilt = head_held(4);
  if (pan == 0 && tilt == 0) return;
  const bool ok = req_.ask(request::Request::head(request::Asker::Mind, 0, 0)).accepted;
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
    if (kilo_.now.owner.random() && alive_.trick_asked()) return true;
    trick_wake_ = false;  // the runner resumes afresh: its behaviour asserts its posture again
    logf(log_, LogLevel::Info, "random mode: the tricks asked for are over: the behaviour goes on");
    return calm;
  }
  const behaviour::Choice* c = runner_.record().choice;
  if (calm || c == nullptr || !alive_.trick_waiting() || !kilo_.now.owner.random()) return calm;
  if (c->chosen != behaviour::kNap && c->chosen != behaviour::kGreet && c->chosen != behaviour::kStartle) return calm;
  trick_wake_ = true;
  // standing and staying so (not on his way down for a nap): he stays up; else he sits
  bool standing = kilo_.now.sensed.is() == intent::State::Standing &&
                  (!kilo_.now.owner.posing() || kilo_.now.owner.posing_to(KILO_POSTURE_STAND));
  bool ok = req_.posture(request::Asker::Behaviour, standing ? "stand" : "sit", -1, "random mode").accepted;
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "random mode: up for the trick asked for: the behaviour paused, %s%s",
       standing ? "standing" : "sitting", ok ? "" : " (refused)");
  return true;
}

// Something rushes at him in the random mode: he braces, unless the request path says who has him instead (recorded).
void Mind::startle() {
  if (!req_.startle(runner_.root().safety(), sitting_variant_).accepted) return;
  own_move(touches().posture_move_s);
  runner_.startle();
}

// BLUE (after the stop) and RED (after backing off): sit, and the behaviour runner's sitting variant.
void Mind::sit_and_behave() {
  if (exploring()) {  // he sits for it, and goes on from there when the mode's next act asks for his legs (behaviour/explore.h)
    runner_.context().data.forget_goals();
    req_.posture(request::Asker::Guard, "sit", -1, "guard");
    return;
  }
  if (behaviour_active()) {
    sitting_variant_ = true;
    runner_.context().data.forget_goals();  // the tree re-asserts its posture, now as a sit
    req_.posture(request::Asker::Guard, "sit", -1, "guard");
    return;
  }
  // No mode is on: he sits, and that is all. Nothing of the behaviour runs until a key starts it (A5, C7).
  req_.posture(request::Asker::Guard, "sit", -1, "guard");
}

// ---- the self-measurement, as the remote starts it (C5 twice) --------------------------------


// ---- the behaviour runner, as the remote starts and stops it --------------------------------

bool Mind::RunnerHook::start(request::Asker who, bool exploring, const char** what) {
  Mind& m = m_;
  *what = nullptr;
  if (state::Owner::person((uint8_t)who)) m.lie_spent_ = false, m.lie_asked_ = true;  // a person asks: lying, he gets up by himself for it
  if (m.behaviour_active()) {
    m.explore(exploring);
    return true;
  }
  if (m.kilo_.now.reading.failed()) {
    *what = "his motion sensor has failed: he can only lie down";
    return false;
  }
  if (m.runner_.poweroff_requested()) {
    *what = "the wind-down asked for poweroff";
    return false;
  }
  if (exploring && m.kilo_.now.sight.failed != 0) {
    *what = "a core of sight's has failed: he cannot explore before the next start";
    return false;
  }
  if (m.behaviour_on_) m.runner_.restart();  // stopped before (by the remote): a fresh run
  m.behaviour_on_ = true;
  m.behaviour_mode((uint8_t)who);
  m.explore(exploring);
  m.runner_started_us_ = m.clock_.now_us();
  format(what_, sizeof what_, "seed %u, personality %s", (unsigned)m.cfg_.seed, personality(m.cfg_).name);
  *what = what_;  // in the remote's line (one line per key)
  return true;
}

void Mind::RunnerHook::stop() {
  m_.runner_.stop();
  m_.explore(false);
  m_.behaviour_mode();
  m_.alive_.stop();
  m_.sitting_variant_ = false;
  // (the mode's last look is over with it: the head back to where his posture has it, at the rate of his looks)
  m_.req_.head_release(request::Asker::Behaviour);
}

// C7 while he explores: a look around now (behaviour/explore.h).
bool Mind::RunnerHook::look_about(const char** what) {
  m_.runner_.context().data.look_about = true;
  const kilo_rec_act_t a = {0, KILO_ACT_LOOK, KILO_ACT_EVENT_ASKED, KILO_KEY_REASON_NONE, 0, 0, 0, 0, 0, 0, 0};
  m_.recorder_.typed(KILO_WALK_RECORD_ACT, &a, sizeof a);
  *what = "exploring: a look around";
  return true;
}

// The behaviour's setting: the exploring mode's (C7), or the random mode's (A5). Exploring, sight is in use (asked of the
// request path: with no camera he explores by what the behaviour does without one); ACT says when it began and ended.
void Mind::explore(bool on, uint8_t why) {
  behaviour::Context& ctx = runner_.context();
  if (on == ctx.exploring) return;
  ctx.exploring = on;
  ctx.data.acting = ctx.data.look_about = false;
  const kilo_rec_act_t a = {0, KILO_ACT_NONE, (uint8_t)(on ? KILO_ACT_EVENT_MODE_ON : KILO_ACT_EVENT_MODE_OFF), why, 0, 0, 0, 0, 0, 0, 0};
  recorder_.typed(KILO_WALK_RECORD_ACT, &a, sizeof a);
  if (on) {  // (the floor he knew is of before the mode: state/reading.h OffFeet::began)
    kilo_.now.off_feet.began++;
    if (map_ != nullptr) map_->told(kilo_.now.off_feet);
  }
  sight_asked_as_ = 0;  // (on: sight_rules asks, now and whenever what refused it is over)
  if (!on && (kilo_.now.sight.by & KILO_SIGHT_USE_MODE) != 0) sight_wanted(false);
  // (the mode's last look is over with it: the head back to where his posture has it, at the rate of his looks)
  if (!on) req_.head_release(request::Asker::Behaviour);
}

// A5 while the runner runs: one of the alive layer's tricks (behaviour/alive.h).
bool Mind::RunnerHook::trick(const char** what) {
  m_.lie_spent_ = false, m_.lie_asked_ = true;  // (as start())
  return m_.alive_.request_trick((double)m_.clock_.now_us() / 1e6, what);
}

// The trick A5 asked for, refused after it was taken: the key's refusal (its refused signal, Mind::signal_events).
const char* Mind::RunnerHook::trick_refused(uint8_t* reason) { return m_.alive_.asked_refused(reason); }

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
  out.fallen = m_.kilo_.now.sensed.down();  // the one down (state/sensed.h)
  out.moving = m_.kilo_.now.owner.streaming();
  // the battery as Kilo::now.battery judged it this pass (before the runner's tick): at rest, a
  // walk's sag does not send him to rest
  out.battery_level = m_.kilo_.now.battery.level();
  out.battery_mv = m_.kilo_.now.battery.now().rested_mv;
  for (int i = 0; i < m_.n_events_; i++) out.events[i] = m_.events_[i];
  out.n_events = m_.n_events_;
  out.event_count = m_.event_count_;
}

bool Mind::Body::posture(const char* name, int8_t balance) {
  m_.own_move(m_.touches().posture_move_s);
  if (m_.sitting_variant_ && (str_eq(name, "stand") || str_eq(name, "balance") || str_eq(name, "stance"))) {
    logf(m_.log_, LogLevel::Info, "behaviour: posture %s: sit (the sitting variant)", name);
    name = "sit";
    balance = -1;
  }
  return m_.req_.posture(request::Asker::Behaviour, name, balance, "behaviour").accepted;
}

bool Mind::Body::look(double pan, double tilt) {
  m_.own_move(m_.touches().look_move_s, KILO_OWN_MOVE_HEAD);
  return m_.req_.ask(request::Request::head(request::Asker::Behaviour, pan, tilt)).accepted;
}

// Where the board's rules and the servos have the head now, by what was sent (the belief every stage of sight goes by).
bool Mind::Body::head(double* pan, double* tilt, double* dps) {
  const state::Reading& r = m_.kilo_.now.reading;
  *dps = m_.look_dps();
  if (!r.any()) return false;
  const uint64_t now = m_.clock_.now_us();
  const double tick = r.t.tick + (now > r.at_us ? (double)(now - r.at_us) / (KILO_TICK_MS * 1000.0) : 0);
  double p[2] = {}, t[2] = {};
  cross::head_turned(m_.kilo_.body, m_.kilo_.now.sent, tick, tick, p, t);
  *pan = p[1], *tilt = t[1];
  return true;
}

// The exploring mode's walk: a turn on the spot, or ahead. Ahead it is refused, as a key's is, while the distance guard
// holds or something is nearer than a walk would stop for (guard/guard.h).
uint8_t Mind::Body::walk(bool turn, bool left, double mm_s) {
  char why[112];
  if (!turn && mm_s > 0 && m_.guard_.refuses_forward(why, sizeof why)) {
    m_.guard_.count_refused();
    return KILO_KEY_REASON_DISTANCE_GUARD;
  }
  engine::WalkGoal g;
  g.direction = turn ? (left ? engine::Direction::Left : engine::Direction::Right) : mm_s < 0 ? engine::Direction::Back : engine::Direction::Forward;
  if (!turn) g.speed_mm_s = (planner::real)(mm_s < 0 ? -mm_s : mm_s);
  const request::Answer a = m_.req_.ask(request::Request::walking(request::Asker::Behaviour, g));
  return a.accepted ? (uint8_t)KILO_KEY_REASON_NONE : a.reason != KILO_KEY_REASON_NONE ? a.reason : (uint8_t)KILO_KEY_REASON_OTHER;
}

void Mind::Body::walk_stop() {
  if (m_.kilo_.now.owner.walking()) m_.req_.halt_walk();
}

bool Mind::Body::standing() {
  const state::Owner& o = m_.kilo_.now.owner;
  return m_.still() == intent::State::Standing && !o.posing() && !o.trick();
}

bool Mind::Body::sat() {
  const uint8_t asked = m_.kilo_.now.asked.now().posture;
  return asked == KILO_POSTURE_SIT || asked == KILO_POSTURE_REST;
}

// (a small move of his own has his head while it plays: an act waits for its end)
bool Mind::Body::free() {
  const state::Owner& o = m_.kilo_.now.owner;
  return !o.alive_waits() && !o.playing() && !o.measuring();
}

uint32_t Mind::Body::play(const char* trick) {
  // one of the original's (engine/skill.h): from where the state estimate has him (as a key's trick), else
  // the posture the tree holds; made a slice a pass
  uint8_t at = m_.kilo_.now.sensed.where();
  if (at != KILO_POSTURE_STAND && at != KILO_POSTURE_SIT) at = m_.sitting_variant_ ? KILO_POSTURE_SIT : KILO_POSTURE_STAND;
  engine::MakeAsk a;
  a.name = trick;
  a.from = at;
  m_.req_.release(ticket_);  // a trick asked before and not yet played: this one in its place
  request::Answer made = m_.req_.ask(request::Request::making(request::Asker::Behaviour, a));
  ticket_ = made.id;
  if (!made.accepted) {
    m_.req_.release(ticket_);
    ticket_ = 0;
    return 0;
  }
  m_.own_move(m_.touches().trick_move_s);
  making_ = kMadeHandle | ++seq_;
  poll();
  return making_ != 0 ? making_ : made_for_;
}

void Mind::Body::poll() {
  if (making_ == 0) return;
  engine::PlanState s = m_.req_.maker().state(ticket_);
  if (s == engine::PlanState::Planning) return;
  uint32_t h = making_;
  making_ = 0;
  const engine::Made* made = m_.req_.maker().ready(ticket_);
  play_ = made != nullptr ? m_.req_.ask(request::Request::play(request::Asker::Behaviour, *made->trick)).id : 0;
  m_.req_.release(ticket_);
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
    m_.req_.release(ticket_);
    ticket_ = 0;
    return;
  }
  handle = real(handle);
  if (m_.player_.result().play == handle) m_.req_.cancel_play();
}

void Mind::Body::beep(const uint16_t (*)[2], int) { unsupported_beeps++; }  // the body has no beep from the mind: counted

void Mind::Body::provide(behaviour::BehaviourPercepts& p, double* startle) {
  // what Percepts knows, face false (no camera)
  const perception::Percepts& pc = m_.percepts_;
  p.face = false;
  p.pet = pc.pet();
  p.near = pc.near();
  p.clear = pc.clear();
  p.tilted = pc.tilted();
  p.tap = pc.tap();
  p.picked_up = pc.picked_up();
  *startle = pc.startle() ? 1.0 : 0.0;
}

}  // namespace kilo
