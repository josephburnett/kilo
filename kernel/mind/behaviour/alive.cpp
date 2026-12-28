#include "behaviour/alive.h"
#include "engine/posture.h"
#include "engine/rest.h"
#include "link/consts.h"
#include "remote/client.h"
#include "remote/keys.h"
#include "tricks/model.h"
#include "util/dmath.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/logring.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {
namespace behaviour {

namespace {

// SIT as the body holds it (spec [[postures]] sit), canonical order: pan, tilt, tail, shoulders LF RF RB LB,
// knees LF RF RB LB.
const int8_t (&kSit)[KILO_JOINT_COUNT] = engine::kPostureRows[KILO_POSTURE_ROW_SIT].ang;
enum : int { kTail = 2, kShLF = 3, kShRF = 4, kShRB = 5, kShLB = 6, kKnLF = 7, kKnRF = 8, kKnRB = 9, kKnLB = 10 };
// legs and tail (legacy slots 2, 8-15): the head stays the tree's
constexpr uint16_t kSitMask = (1u << 2) | 0xFF00u;

}  // namespace

const char* alive_move_name(AliveMove m) {
  static const char* const kNames[] = {"shift",  "lean", "height", "dip",  "sway",   "look",
                                       "stretch", "hips", "tail",   "paw",  "shrug",  "flinch",
                                       "glance", "scan", "cock",   "wave", "twitch", "tail_side"};
  static_assert(sizeof kNames / sizeof kNames[0] == (int)AliveMove::kCount, "a name for every move");
  return (int)m < (int)AliveMove::kCount ? kNames[(int)m] : "none";
}

bool head_move(AliveMove m) {
  return m == AliveMove::Look || m == AliveMove::Glance || m == AliveMove::Scan || m == AliveMove::Cock;
}
bool tail_move(AliveMove m) {
  return m == AliveMove::Tail || m == AliveMove::Wave || m == AliveMove::Twitch || m == AliveMove::TailSide;
}

Alive::Alive(SerialLink& link, request::Requests& requests, LogRing& log, uint64_t seed, const Personality& personality)
    : link_(link), req_(requests), owner_(requests.owner()), player_(requests.player()), maker_(requests.maker()), log_(log), rng_(seed ^ 0xA11FEull), n_(requests.body().numbers.loops.alive), pers_(personality),
      trick_rng_(seed ^ 0x7121CC5ull) {
  // the personality's stretch made ahead (the maker, a slice a pass), from STAND and from SIT
  for (int k = 0; k < pers_.n_alive_tricks; k++)
    if (str_eq(pers_.alive_tricks[k], "stretch")) maker_.warm_stretch((planner::real)trick_speed());
}

intent::State Alive::moves_from() const {
  if (!owner_.small_move()) return intent::State::Unknown;
  return player_.trick() == &small_.standing() ? intent::State::Standing : intent::State::Sitting;  // (the flinch too)
}

void Alive::give_way() {
  if (moves_from() == intent::State::Standing && !player_.stopping()) stop();
}

intent::State Alive::wanted(uint8_t asked, uint8_t where) const {
  // a move or a trick of ours to its end (the player clears the posture goal while it plays, and latches its
  // end posture after)
  if (owner_.small_move()) return moves_from();
  if (trick_playing()) return held_;
  // what was asked (Kilo::now.asked: the goal latched, else the end posture of the trick that ended); nothing
  // asked (a play refused after one that ended): where the state estimate has him settled, as a key's trick
  // is made from (remote.cpp); not settled, no posture to move from
  uint8_t code = asked != state::kNoPosture ? asked : where;
  if (code == KILO_POSTURE_STAND) return intent::State::Standing;
  if (code == KILO_POSTURE_SIT) return intent::State::Sitting;
  return intent::State::Unknown;
}

// Settled in the posture by the state estimate, or our own move before ended where it began.
bool Alive::ready(uint8_t where, uint8_t posture) const {
  if (where == posture) return true;
  const tricks::PlayResult& r = player_.result();
  const tricks::Trick* t = player_.trick();
  bool ours = t == &small_.sitting() || t == &small_.standing() || (lib_ != nullptr && t == lib_);
  return ours && t->end_posture == posture && r.state == tricks::PlayState::Done && r.reason == tricks::kDone &&
         (r.play == play_ || r.play == lib_play_);
}

void Alive::enter(intent::State v, double now) {
  held_ = v;
  entered_ = now;
  next_at_ = now + n_.settle_s + draw_from(rng_, n_.first_pause_s);
  if (trick_at_ == 0 && pers_.n_alive_tricks > 0 && pers_.alive_trick_every_s > 0)
    trick_at_ = now + pers_.alive_trick_every_s * trick_rng_.uniform(n_.trick_every_spread[0], n_.trick_every_spread[1]);
  if (v == intent::State::Standing) {
    logf(log_, LogLevel::Info, "alive: standing (%s)", mode_ == Mode::Random ? "the random mode" : "idle");
  } else if (v == intent::State::Sitting) {
    next_at_ = now + n_.sit_settle_s + draw_from(rng_, n_.sit_first_pause_s);  // sitting: the first move soon
    look_at_ = now + draw_from(rng_, n_.sit_first_look_s);
    logf(log_, LogLevel::Info, "alive: sitting");
  }
}

void Alive::stop() {
  if (looked_) client_look(link_, 0, 0);  // the sitting looks: the head back to straight ahead
  looked_ = false;
  drawn_ = false;  // a move drawn, not yet played: not played
  drawn_scale_ = 1.0;
  if (move_playing() || trick_playing()) req_.stop_play();
  held_ = intent::State::Unknown;
}

// ---- the tricks: every one the engine's, from the pose he holds and back to it -------------------

bool Alive::trick_playing() const {
  return lib_ != nullptr && owner_.plays(lib_play_);
}

const char* Alive::trick_name(int k) const {
  if (k < 0) return "";
  return k < pers_.n_alive_tricks ? pers_.alive_tricks[k] : engine::kSkills[k - pers_.n_alive_tricks].name;
}

// The original firmware's tricks the random mode draws from: every one the model passes
// (engine/skill.h Skills::allowed, the maker's screen), but those on a key and those the personality has its
// own version of. Each is made from the posture he holds (sitting or standing) and comes back to it.
bool Alive::in_pool(int skill) const {
  if (!maker_.skills().allowed(skill)) return false;
  const char* name = engine::kSkills[skill].name;
  if (remote::on_a_key(name)) return false;
  for (int k = 0; k < pers_.n_alive_tricks; k++)
    if (str_eq(pers_.alive_tricks[k], name)) return false;
  return true;
}

// One of the personality's tricks or of the original's in the pool, never `avoid` (the one before it) when
// there are two or more.
int Alive::pick_trick(int avoid) {
  int n = pers_.n_alive_tricks;
  if (n <= 0) return -1;
  int cand[Personality::kMaxAliveTricks + engine::kSkillCount];
  int m = 0;
  for (int k = 0; k < n; k++) cand[m++] = k;
  for (int s = 0; s < engine::kSkillCount; s++)
    if (in_pool(s)) cand[m++] = n + s;
  int at = -1;
  for (int i = 0; i < m; i++)
    if (cand[i] == avoid) at = i;
  if (m == 1 || at < 0) return cand[(int)(trick_rng_.random() * m) % m];
  int k = (int)(trick_rng_.random() * (m - 1)) % (m - 1);
  return cand[k >= at ? k + 1 : k];
}

bool Alive::trick_due(double now) const {
  return pending_ || (trick_at_ > 0 && now >= trick_at_ && pers_.n_alive_tricks > 0);
}

void Alive::chose(uint8_t event, bool asked, int k, const char* why) {
  if (events_ != nullptr && k >= 0) events_->trick_choice(event, asked, trick_name(k), why);
}

// refused: the asked tricks' end is a refusal the key gives (not the random mode ended).
void Alive::drop_asked(const char* why, bool refused) {
  if (!pending_ && !queued_) return;
  if (pending_) chose(KILO_TRICK_CHOICE_DROPPED, true, pending_k_, why);
  if (queued_) chose(KILO_TRICK_CHOICE_DROPPED, true, queued_k_, why);
  if (refused) refuse_asked(trick_name(pending_k_), why, KILO_KEY_REASON_OTHER);  // (it waited in vain for him to sit or stand)
  pending_ = queued_ = false;
}

// A trick a key asked for did not play: owed to the remote as the key's refusal (one at a time; a second before
// the remote took the first is the same refusal to the person, its line kept, the battery kept if either was).
void Alive::refuse_asked(const char* name, const char* why, uint8_t reason) {
  format(refused_, sizeof refused_, "random mode: %s asked for refused: %s", name, why != nullptr ? why : "?");
  if (!refusal_owed_ || refused_reason_ != KILO_KEY_REASON_BATTERY) refused_reason_ = reason;
  refusal_owed_ = true;
}

const char* Alive::asked_refused(uint8_t* reason) {
  if (!refusal_owed_) return nullptr;
  *reason = refused_reason_;
  refusal_owed_ = false;
  return refused_;
}

// One trick per press: one under way (playing, or waiting while he gets up or a move ends) and one next.
bool Alive::request_trick(double now, const char** what) {
  if (pers_.n_alive_tricks == 0) {
    *what = "random mode: no tricks in the personality (alive.tricks)";
    return false;
  }
  bool playing = trick_playing();
  if (queued_ || (pending_ && playing)) {
    format(what_, sizeof what_, "random mode: %s is next already (one trick under way and one next at most)",
           trick_name(queued_ ? queued_k_ : pending_k_));
    *what = what_;
    return false;
  }
  if (pending_) {  // the one asked before is not playing yet (he is getting up, or a move ends): this one after it
    queued_k_ = pick_trick(pending_k_);
    queued_ = true;
    chose(KILO_TRICK_CHOICE_QUEUED, true, queued_k_);
    format(what_, sizeof what_, "random mode: %s after the %s asked for", trick_name(queued_k_),
           trick_name(pending_k_));
    *what = what_;
    return true;
  }
  pending_k_ = pick_trick(last_trick_);
  pending_ = true;
  pending_at_ = now;
  chose(KILO_TRICK_CHOICE_DRAWN, true, pending_k_);
  const char* name = trick_name(pending_k_);
  if (playing)
    format(what_, sizeof what_, "random mode: %s after the %s playing", name, last_trick());
  else if (owner_.playing())
    format(what_, sizeof what_, "random mode: %s after the move playing", name);
  else if (held_ == intent::State::Unknown)
    format(what_, sizeof what_, "random mode: %s once he sits or stands for it", name);
  else
    format(what_, sizeof what_, "random mode: %s now", name);
  *what = what_;
  return true;
}

// The personality's pace for the tricks (alive.trick_speed).
double Alive::trick_speed() const {
  return d_clamp(pers_.alive_trick_speed > 0 ? pers_.alive_trick_speed : 1.0, n_.trick_speed_range[0], n_.trick_speed_range[1]);
}

// Plays the trick asked for or due: its variant for the pose held. False: none played (or, making_k_ set,
// it is still being made).
bool Alive::play_trick(double now) {
  const bool drawn = !pending_ && making_k_ < 0;
  int k = pending_ ? pending_k_ : drawn ? pick_trick(last_trick_) : making_k_;
  if (drawn) chose(KILO_TRICK_CHOICE_DRAWN, false, k);
  making_k_ = -1;
  // every one the maker's (engine/maker.h), from the pose he holds and back to it, at the personality's pace
  engine::MakeAsk a;
  a.name = trick_name(k);
  // from the pose he holds: the layer's posture (standing or sitting)
  a.from = held_ == intent::State::Standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT;
  a.tempo = (planner::real)trick_speed();
  // the original's (engine/skill.h; the personality's sniff and check_around too) and the stretch take
  // passes to make: asked now, made a slice a loop pass; the trick stays due, and nothing else starts meanwhile
  const bool skill = k >= pers_.n_alive_tricks || (k >= 0 && engine::find_skill(trick_name(k)) >= 0);
  if (skill || (k >= 0 && str_eq(trick_name(k), "stretch"))) {
    ticket_ = req_.ask(request::Request::making(request::Asker::Idle, a)).id;
    if (maker_.state(ticket_) == engine::PlanState::Planning) {
      making_k_ = k;
      return false;
    }
  }
  bool asked = pending_;
  pending_ = false;
  if (asked && queued_) {  // the one asked after it is now the next
    pending_k_ = queued_k_;
    pending_ = true;
    queued_ = false;
    pending_at_ = now;
  }
  asked_playing_ = asked;
  double every = pers_.alive_trick_every_s > 0 ? pers_.alive_trick_every_s : 0;
  if (k < 0) return false;
  const char* name = trick_name(k);
  bool standing = held_ == intent::State::Standing;
  bool mirror = false;
  if (str_eq(name, "wash_face")) {
    // the face wash (engine/paw.h): a front paw lifted on three feet, the side and the strokes drawn; sitting,
    // he stands up for it first and sits back down after
    a.count = n_.wash_strokes_min + (int)(trick_rng_.random() * 3) % 3;
    mirror = trick_rng_.random() < 0.5;
  } else if (str_eq(name, "pee")) {
    // the pee (engine/pee.h): the weight onto three feet first, then a hind leg lifted, held, the tail
    // twitching, back; from the pose he holds (sitting: up to standing and back), the leg and the twitches drawn
    a.count = n_.pee_twitches_min + (int)(trick_rng_.random() * 3) % 3;
    mirror = trick_rng_.random() < 0.5;
  }
  if (!skill && !str_eq(name, "stretch")) ticket_ = req_.ask(request::Request::making(request::Asker::Idle, a)).id;  // made at once
  const engine::Made* made = maker_.ready(ticket_);
  const tricks::Trick* t = made != nullptr ? made->trick : nullptr;
  const char* why = t != nullptr ? nullptr : maker_.why(ticket_);
  uint8_t reason = maker_.reason(ticket_);
  const uint8_t q6 = tricks::kSpeedUnity;  // the engine's moves: the personality's pace is in their frames
  uint32_t play = 0;
  if (t != nullptr) {
    request::Answer pa = req_.ask(request::Request::play(request::Asker::Idle, *t, mirror, q6));
    play = pa.id;
    if (!pa.accepted) why = pa.detail, reason = pa.reason;
  }
  maker_.release(ticket_);  // played or not: the maker holds nothing more for it
  ticket_ = 0;
  last_trick_ = k;
  if (play == 0) {
    trick_failures_++;
    trick_at_ = every > 0 ? now + every * trick_rng_.uniform(n_.trick_every_spread[0], n_.trick_every_spread[1]) : 0;
    chose(KILO_TRICK_CHOICE_DROPPED, asked, k, why != nullptr ? why : "?");
    if (asked) refuse_asked(name, why, reason);  // the key's refusal; one the layer drew itself: silent
    return false;
  }
  lib_ = t;
  lib_name_ = t->name;
  lib_play_ = play;
  tricks_++;
  uint32_t ticks = 0;
  tricks::total_ticks(*t, q6, &ticks);
  double end = now + ticks * kTickS;
  trick_at_ = every > 0 ? end + every * trick_rng_.uniform(n_.trick_every_spread[0], n_.trick_every_spread[1]) : 0;
  next_at_ = end + (standing ? trick_rng_.uniform(n_.stand_pause_min_s, n_.stand_pause_max_s)
                              : trick_rng_.uniform(n_.sit_pause_min_s, n_.sit_pause_max_s));
  logf(log_.status(), LogLevel::Info, "alive: trick %s (%s, %u ticks at %u/64%s)", trick_name(k),
       standing ? "standing" : "sitting", (unsigned)ticks, (unsigned)q6, asked ? ", asked for" : "");
  return true;
}

void Alive::leave() { stop(); }

const double* alive_weights(const AliveNumbers& n, bool standing) {
  static_assert(sizeof n.stand_weights / sizeof n.stand_weights[0] == (int)AliveMove::kCount, "a weight for every move");
  static_assert(sizeof n.sit_weights / sizeof n.sit_weights[0] == (int)AliveMove::kCount, "a weight for every move");
  return standing ? n.stand_weights : n.sit_weights;
}

AliveMove Alive::pick(bool standing) {
  const double* w = alive_weights(n_, standing);
  double total = 0;
  for (int i = 0; i < (int)AliveMove::kCount; i++)
    if (i != (int)last_) total += w[i];
  double r = rng_.uniform(0, total);
  for (int i = 0; i < (int)AliveMove::kCount; i++) {
    if (i == (int)last_) continue;
    if (r < w[i]) return (AliveMove)i;
    r -= w[i];
  }
  return standing ? AliveMove::Look : AliveMove::Shift;
}

// ---- standing: the body over STAND's feet ----------------------------------------------------------

namespace {
// STAND as the body holds it (spec [[postures]] stand), canonical order
const int8_t (&kStand)[KILO_JOINT_COUNT] = engine::kPostureRows[KILO_POSTURE_ROW_STAND].ang;
// legs and tail (legacy slots 2, 8-15); the head (0, 1) too for a look
constexpr uint16_t kStandMask = (1u << 2) | 0xFF00u;

int floor_i(double v) {
  int i = (int)v;
  return (double)i > v ? i - 1 : i;
}

// The foot of a leg at whole-degree joint angles (the frames' resolution), body frame (x, z down).
void foot_at(const planner::BodyModel& m, int leg, int sh, int kn, double* x, double* z) {
  planner::real fx, fz;
  engine::leg_foot(m, leg, (planner::real)sh, (planner::real)kn, &fx, &fz);
  *x = (double)fx;
  *z = (double)fz;
}
}  // namespace

bool stand_legs(const planner::BodyModel& m, const BodyPose& p, double ang[KILO_JOINT_COUNT]) {
  planner::real xs[planner::kLegs], zs[planner::kLegs], h = 0;
  for (int leg = 0; leg < planner::kLegs; leg++) {
    double x, z;
    foot_at(m, leg, kStand[3 + leg], kStand[7 + leg], &x, &z);
    xs[leg] = (planner::real)(x - p.xs);  // the body forward by xs over the feet
    h += (planner::real)z / planner::kLegs;
  }
  planner::leg_lengths(m, xs, h + (planner::real)p.dh, (planner::real)p.pitch, (planner::real)p.roll, zs);
  bool ok = true;
  struct Cand {
    int s, k;
    double ex, ez;
  } cand[planner::kLegs][4];
  for (int leg = 0; leg < planner::kLegs; leg++) {
    if (!m.reachable(xs[leg], zs[leg])) ok = false;
    planner::real sh, kn;
    engine::leg_joints(m, leg, xs[leg], zs[leg], &sh, &kn);
    // the whole degrees (a frame's) about it: each leg's four nearest
    for (int a = 0; a < 2; a++)
      for (int b = 0; b < 2; b++) {
        Cand& c = cand[leg][a * 2 + b];
        c.s = floor_i(sh) + a;
        c.k = floor_i(kn) + b;
        double x, z;
        foot_at(m, leg, c.s, c.k, &x, &z);
        c.ex = x - (double)xs[leg];
        c.ez = z - (double)zs[leg];
      }
  }
  // the four legs' choice that keeps the feet on one plane (the errors' twist across the four: a common
  // shift or tilt of the plane is the body a hair elsewhere, a twist lifts a foot) and each foot near its place
  double best = 1e18;
  int pick[planner::kLegs] = {0, 0, 0, 0};
  for (int n = 0; n < 256; n++) {
    int c[planner::kLegs] = {n & 3, (n >> 2) & 3, (n >> 4) & 3, (n >> 6) & 3};
    double tz = cand[0][c[0]].ez - cand[1][c[1]].ez + cand[2][c[2]].ez - cand[3][c[3]].ez;
    double tx = cand[0][c[0]].ex - cand[1][c[1]].ex + cand[2][c[2]].ex - cand[3][c[3]].ex;
    double e = tz * tz + tx * tx;
    for (int leg = 0; leg < planner::kLegs; leg++)
      e += 0.25 * (cand[leg][c[leg]].ex * cand[leg][c[leg]].ex + cand[leg][c[leg]].ez * cand[leg][c[leg]].ez);
    if (e < best) {
      best = e;
      for (int leg = 0; leg < planner::kLegs; leg++) pick[leg] = c[leg];
    }
  }
  for (int leg = 0; leg < planner::kLegs; leg++) {
    ang[3 + leg] = cand[leg][pick[leg]].s;
    ang[7 + leg] = cand[leg][pick[leg]].k;
  }
  ang[0] = kStand[0];
  ang[1] = kStand[1];
  ang[2] = kStand[2];
  return ok;
}

// A standing pose the layer may take: the feet in reach, the centre of mass stand_margin_mm inside the four
// feet, no leg servo past [alive] stand_load_kgcm (the model's rest and its loads).
namespace {
bool stand_fits(const state::Body& model, const BodyPose& p) {
  const double margin = model.numbers.loops.alive.stand_margin_mm;
  double a[KILO_JOINT_COUNT];
  if (!stand_legs(model, p, a)) return false;
  planner::real xs[planner::kLegs], zs[planner::kLegs];
  engine::Joints j;
  for (int k = 0; k < (int)KILO_JOINT_COUNT; k++) j.a[k] = (planner::real)a[k];
  for (int leg = 0; leg < planner::kLegs; leg++) {
    double x, z;
    foot_at(model, leg, (int)a[3 + leg], (int)a[7 + leg], &x, &z);
    xs[leg] = (planner::real)x;
    zs[leg] = (planner::real)z;
  }
  if ((double)planner::stability(model, xs, zs, 0xF, (planner::real)p.pitch, (planner::real)p.roll) < margin)
    return false;
  engine::Rest r = engine::rest(model, engine::Servos::Calibrated, j);
  if ((r.contacts & engine::kFeet) != engine::kFeet && engine::support_margin(model, engine::Servos::Calibrated, j, r) <
                                                          (planner::real)margin)
    return false;
  return (double)engine::worst_load(model, engine::Servos::Calibrated, j, r).kgcm <= model.numbers.alive.stand_load_kgcm;
}
}  // namespace

// A standing move: up to five keyframes off STAND, then STAND again. Every move carries the head and the
// tail (the joint mask has them): the head starts and ends where a SET_HEAD hold has it (head_pan,
// head_tilt), the tail at STAND's. The head's and the tail's moves are most of them; a head move has the
// tail with it now and then (at once, or after it, as a cat does), a tail move a look, and the rare body
// move (a weight shift, a lean, a dip ...) always a look. The body's poses are small and scaled down until
// they fit (stand_fits); scale: the body's share as drawn (poll() draws again smaller when the model says
// it tips him).
void SmallMaker::plan_stand(const state::Body& model, AliveMove m, double scale, double head_pan, double head_tilt) {
  const AliveNumbers& own = model.numbers.loops.alive;
  const auto& o = model.numbers.loops.idle_stand;
  auto draw = [&](const double (&r)[2]) { return draw_from(rng_, r); };
  const double side = rng_.random() < 0.5 ? -1 : 1;
  struct F {
    BodyPose p;
    double pan, tilt, tail, dur, hold;
    bool head, tl;  // this frame sets the head / the tail (else they stay where the frame before had them)
  };
  F f[kMaxSteps];
  int n = 0;
  // (its two times in braces: drawn in that order by every compiler, so that the laptop makes the move Kilo made)
  struct Times {
    double dur, hold;
  };
  auto add = [&](Times t) -> F* {
    if (n >= kMaxSteps - 1) return nullptr;
    f[n] = {{0, 0, 0, 0}, 0, 0, 0, t.dur, t.hold, false, false};
    return &f[n++];
  };
  auto look = [&](F* k, double s, double pan_lo, double pan_hi) {
    if (k == nullptr) return;
    k->head = true;
    k->pan = s * rng_.uniform(pan_lo, pan_hi);
    k->tilt = rng_.uniform(own.stand_look_tilt_lo_deg, own.stand_look_tilt_hi_deg);
  };
  auto tail_at = [&](F* k, double deg) {
    if (k == nullptr) return;
    k->tl = true;
    k->tail = d_clamp(deg, -own.tail_side_deg, own.tail_side_deg);
  };
  // a tail swish over the frames from `from` on: one way, the other, as a cat's while it looks
  auto swish_along = [&](int from) {
    double a = draw(o.swish_deg), sd = rng_.random() < 0.5 ? -1 : 1;
    for (int i = from; i < n; i++, sd = -sd) tail_at(&f[i], sd * a);
  };
  const bool body = !head_move(m) && !tail_move(m);
  switch (m) {
    case AliveMove::Look: {  // the head turned and tilted, held; now and then the other way too
      look(add({draw(o.look_turn_s), draw(o.look_hold_s)}), side, o.look_pan_from_deg, own.stand_look_pan_deg);
      if (rng_.random() < o.look_back_chance)
        look(add({draw(o.look_back_turn_s), draw(o.look_back_hold_s)}), -side, o.look_pan_from_deg, own.stand_look_pan_deg);
      break;
    }
    case AliveMove::Glance: {  // a quick look to a side, a moment, back
      F* k = add({draw(o.glance_turn_s), draw(o.glance_hold_s)});
      look(k, side, o.glance_pan_from_deg, own.stand_look_pan_deg);
      if (k != nullptr) k->tilt = draw(o.glance_tilt_deg);
      break;
    }
    case AliveMove::Scan: {  // a slow scan from one side to the other
      double tilt = draw(o.scan_tilt_deg);
      F* k = add({draw(o.scan_turn_s), draw(o.scan_hold_s)});
      look(k, side, o.scan_pan_from_deg, own.stand_look_pan_deg);
      if (k != nullptr) k->tilt = tilt;
      k = add({draw(o.scan_across_s), draw(o.scan_end_s)});
      look(k, -side, o.scan_pan_from_deg, own.stand_look_pan_deg);
      if (k != nullptr) k->tilt = tilt + draw(o.scan_tilt_change_deg);
      break;
    }
    case AliveMove::Cock: {  // the head up (or down) a little to one side, held, as at a sound
      F* k = add({draw(o.cock_turn_s), draw(o.cock_hold_s)});
      look(k, side, o.cock_pan_deg[0], o.cock_pan_deg[1]);
      if (k != nullptr)
        k->tilt = rng_.random() < o.cock_up_chance ? rng_.uniform(o.cock_tilt_from_deg, own.stand_look_tilt_hi_deg)
                                                   : rng_.uniform(own.stand_look_tilt_lo_deg, -o.cock_tilt_from_deg);
      break;
    }
    case AliveMove::Tail: {  // a swish: one way, the other, a little back
      double a = draw(o.tail_deg);
      tail_at(add({draw(o.tail_turn_s), draw(o.tail_hold_s)}), side * a);
      tail_at(add({draw(o.tail_turn_s), draw(o.tail_hold_s)}), -side * a);
      tail_at(add({draw(o.tail_turn_s), draw(o.tail_hold_s)}), side * a * o.tail_last_share);
      break;
    }
    case AliveMove::Wave: {  // a slow wave, side to side, dying away
      double a = rng_.uniform(o.wave_from_deg, own.tail_side_deg);
      for (int i = 0; i < 4; i++)
        tail_at(add({draw(o.wave_turn_s), o.wave_hold_s}), (i % 2 == 0 ? side : -side) * a * (1 - o.wave_fade * i));
      break;
    }
    case AliveMove::Twitch: {  // the tail flicks: two quick small ones
      double a = draw(o.twitch_deg);
      tail_at(add({draw(o.twitch_turn_s), o.twitch_hold_s}), side * a);
      tail_at(add({draw(o.twitch_turn_s), draw(o.twitch_rest_s)}), 0);
      tail_at(add({draw(o.twitch_turn_s), o.twitch_hold_s}), side * a);
      break;
    }
    case AliveMove::TailSide: {  // the tail laid to one side, held a while
      F* k = add({draw(o.tail_side_turn_s), draw(o.tail_side_hold_s)});
      tail_at(k, side * rng_.uniform(o.tail_side_from_deg, own.tail_side_deg));
      break;
    }
    case AliveMove::Shift: {  // the weight onto one side's feet
      F* k = add({draw(o.body_turn_s), draw(o.body_hold_s)});
      if (k != nullptr) k->p = {0, side * draw(o.shift_roll_deg), 0, 0};
      break;
    }
    case AliveMove::Lean: {  // forward or back over the feet
      F* k = add({draw(o.body_turn_s), draw(o.body_hold_s)});
      if (k != nullptr) k->p = {side * draw(o.lean_pitch_deg), 0, 0, side * draw(o.lean_mm)};
      break;
    }
    case AliveMove::Height: {  // a little crouch, or up a little
      F* k = add({draw(o.body_turn_s), draw(o.body_hold_s)});
      if (k != nullptr) k->p = {0, 0, side < 0 ? -draw(o.crouch_mm) : draw(o.rise_mm), 0};
      break;
    }
    case AliveMove::Dip: {  // a shoulder dipping
      F* k = add({draw(o.body_turn_s), draw(o.body_hold_s)});
      if (k != nullptr) k->p = {draw(o.dip_pitch_deg), side * draw(o.dip_roll_deg), -draw(o.dip_mm), 0};
      break;
    }
    case AliveMove::Sway: {
      double a = draw(o.sway_roll_deg);
      F* k = add({draw(o.sway_turn_s), o.sway_hold_s});
      if (k != nullptr) k->p = {0, side * a, 0, 0};
      k = add({draw(o.sway_across_s), o.sway_hold_s});
      if (k != nullptr) k->p = {0, -side * a, 0, 0};
      break;
    }
    default: {  // Stretch (and any other): nose down, a little lower, held
      F* k = add({draw(o.stretch_turn_s), draw(o.stretch_hold_s)});
      if (k != nullptr) k->p = {draw(o.stretch_pitch_deg), 0, -draw(o.stretch_mm), -draw(o.stretch_mm)};
      break;
    }
  }
  // the companions: a body move always looks (toward the side it shifts to), often swishes too; a head move
  // has the tail now and then, with it or after it; a tail move a look now and then
  if (body) {
    for (int i = 0; i < n; i++) look(&f[i], i % 2 == 0 ? side : -side, o.body_look_pan_from_deg, own.stand_look_pan_deg);
    if (rng_.random() < o.body_swish_chance) swish_along(0);
  } else if (head_move(m)) {
    double r = rng_.random();
    if (r < o.head_swish_chance) {
      swish_along(0);  // the tail with the look
    } else if (r < o.head_after_chance) {  // the tail after it
      double a = draw(o.after_deg);
      tail_at(add({draw(o.after_turn_s), o.after_hold_s}), side * a);
      tail_at(add({draw(o.after_turn_s), o.after_hold_s}), -side * a * o.after_back_share);
    }
  } else if (rng_.random() < o.tail_look_chance) {
    look(&f[0], side, o.look_pan_from_deg, own.stand_look_pan_deg);
  }
  stand_pose_ = {0, 0, 0, 0};
  for (int i = 0; i < n; i++) {
    BodyPose& p = f[i].p;
    p = {p.pitch * scale, p.roll * scale, p.dh * scale, p.xs * scale};
    for (int k = 0; k < 4 && !stand_fits(model, p); k++) p = {p.pitch / 2, p.roll / 2, p.dh / 2, p.xs / 2};
    if (!stand_fits(model, p)) p = {0, 0, 0, 0};
    if (d_fabs(p.pitch) + d_fabs(p.roll) + d_fabs(p.dh) + d_fabs(p.xs) >
        d_fabs(stand_pose_.pitch) + d_fabs(stand_pose_.roll) + d_fabs(stand_pose_.dh) + d_fabs(stand_pose_.xs))
      stand_pose_ = p;
  }
  f[n++] = {{0, 0, 0, 0}, 0, 0, 0, draw(o.back_s), 0, true, true};  // back to STAND, the head to its hold
  double pan = head_pan, tilt = head_tilt, tail = 0;
  for (int i = 0; i < n; i++) {
    tricks::Keyframe& kf = stand_frames_[i];
    mem_zero(&kf, sizeof kf);
    kf.dur = (uint8_t)d_clamp(f[i].dur * kTicksPerS, 1, 255);
    kf.hold = (uint8_t)d_clamp(f[i].hold * kTicksPerS, 0, 255);
    kf.flags = tricks::kCosine;
    double a[KILO_JOINT_COUNT];
    stand_legs(model, f[i].p, a);
    for (int k = 3; k < (int)KILO_JOINT_COUNT; k++) kf.ang[k] = (int8_t)d_iround(a[k]);
    if (i == n - 1) {
      pan = head_pan;
      tilt = head_tilt;
      tail = 0;
    } else {
      if (f[i].head) pan = f[i].pan, tilt = f[i].tilt;
      if (f[i].tl) tail = f[i].tail;
    }
    kf.ang[0] = (int8_t)d_iround(kStand[0] + d_clamp(pan, -own.stand_look_pan_deg, own.stand_look_pan_deg));
    kf.ang[1] = (int8_t)d_iround(kStand[1] + d_clamp(tilt, own.stand_look_tilt_lo_deg, own.stand_look_tilt_hi_deg));
    kf.ang[2] = (int8_t)d_iround(kStand[2] + tail);
  }
  stand_.n_frames = (uint8_t)n;
  stand_.loop_start = 0;
  stand_.loop_end = (uint8_t)(n - 1);
  stand_.repeats = 1;
  stand_.joint_mask = (uint16_t)(kStandMask | 0x3u);
  stand_.flags = 0;
  stand_.end_posture = KILO_POSTURE_STAND;
  stand_.exp_roll = 0;
  stand_.exp_pitch = 0;
  stand_.stop_ticks = 0;
}

// The sitting moves. Each is up to three keyframes off SIT and then back to it; a frame's change of each
// joint is its percentage of the move's amplitude a (degrees, drawn from its row's range of the spec's [loops.idle_sit]), in the
// canonical order: pan, tilt, tail, shoulders LF RF RB LB, knees LF RF RB LB. A sided move is
// mirrored half the time (LF <-> RF, RB <-> LB, the tail negated). The head stays the tree's
// (pan and tilt 0 here; the sitting looks are SET_HEAD, sit_look()), except in the flinch.
// mind/tests/test_alive_sit.py reads this table: every move at its largest amplitude, both sides,
// inside what the model's servos reach (kilo cal show) and resting on the floor with the centre of
// mass inside the feet (engine/rest.h follow()). The test finds a move by its row: keep one a line.
// SIT_MOVES_BEGIN
using Sit = ModelNumbers::Loops::IdleSit;
const SitMoveDef kSitMoves[] = {
    {AliveMove::Shift, "shift", &Sit::shift_deg, true, 1, {{0, 0, 0, 50, -50, 0, 0, 100, -100, 0, 0}}},
    {AliveMove::Lean, "lean", &Sit::lean_deg, true, 1, {{0, 0, 0, 100, 100, 0, 0, 0, 0, 0, 0}}},
    {AliveMove::Dip, "dip", &Sit::dip_deg, true, 1, {{0, 0, 30, 50, 0, 0, 0, 100, 0, 0, 0}}},
    {AliveMove::Sway, "sway", &Sit::sway_deg, true, 2, {{0, 0, 40, 0, 0, 0, 0, 100, -100, 0, 0}, {0, 0, -40, 0, 0, 0, 0, -100, 100, 0, 0}}},
    {AliveMove::Stretch, "stretch", &Sit::stretch_deg, false, 1, {{0, 0, 100, -100, -100, 0, 0, -100, -100, 0, 0}}},
    {AliveMove::Hips, "hips", &Sit::hips_deg, false, 1, {{0, 0, 50, 0, 0, 0, 0, 0, 0, -100, -100}}},
    {AliveMove::Tail, "tail", &Sit::tail_deg, true, 3, {{0, 0, 100, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, -100, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 60, 0, 0, 0, 0, 0, 0, 0, 0}}},
    {AliveMove::Paw, "paw", &Sit::paw_deg, true, 2, {{0, 0, 30, 0, 0, 0, 0, -30, 30, 0, 0}, {0, 0, 30, 100, 0, 0, 0, -30, 30, 0, 0}}},
    {AliveMove::Shrug, "shrug", &Sit::shrug_deg, false, 2, {{0, 0, 0, 0, 0, 0, 0, 100, 100, 0, 0}, {0, 0, 0, 40, 40, 0, 0, 0, 0, 0, 0}}},
    {AliveMove::Flinch, "flinch", &Sit::flinch_deg, false, 1, {{0, 75, 100, -40, -40, 0, 0, -25, -25, 0, 0}}},
};
// SIT_MOVES_END

const SitMoveDef* sit_move_def(AliveMove m) {
  for (const SitMoveDef& d : kSitMoves)
    if (d.move == m) return &d;
  return nullptr;
}

// Plays d on top of SIT into the trick (frames_, then back to SIT). a: the amplitude, mirror: the
// other side; the frames' timing drawn here (quicker for the tail and the flinch).
void SmallMaker::build_sit(const state::Body& model, const SitMoveDef& d, double a, bool mirror, bool head) {
  const auto& o = model.numbers.loops.idle_sit;
  int n = 0;
  auto frame = [&](const double dd[KILO_JOINT_COUNT], double dur_s, double hold_s) {
    tricks::Keyframe& f = sit_frames_[n++];
    mem_zero(&f, sizeof f);
    f.dur = (uint8_t)d_clamp(dur_s * kTicksPerS, 1, 255);
    f.hold = (uint8_t)d_clamp(hold_s * kTicksPerS, 0, 255);
    f.flags = tricks::kCosine;
    for (int k = 0; k < (int)KILO_JOINT_COUNT; k++)
      f.ang[k] = (k == 0 || (k == 1 && !head)) ? tricks::kAngleUnchanged : (int8_t)d_iround((double)kSit[k] + dd[k]);
  };
  bool quick = d.move == AliveMove::Tail || d.move == AliveMove::Flinch;
  for (int i = 0; i < d.n && i < 3; i++) {
    double dd[KILO_JOINT_COUNT];
    for (int k = 0; k < (int)KILO_JOINT_COUNT; k++) dd[k] = d.f[i].c[k] * a / 100.0;
    if (mirror) {  // LF <-> RF, RB <-> LB, the tail the other way
      double t;
      t = dd[kShLF], dd[kShLF] = dd[kShRF], dd[kShRF] = t;
      t = dd[kShRB], dd[kShRB] = dd[kShLB], dd[kShLB] = t;
      t = dd[kKnLF], dd[kKnLF] = dd[kKnRF], dd[kKnRF] = t;
      t = dd[kKnRB], dd[kKnRB] = dd[kKnLB], dd[kKnLB] = t;
      dd[kTail] = -dd[kTail];
    }
    double dur = d.move == AliveMove::Flinch ? o.flinch_turn_s : draw_from(rng_, quick ? o.quick_turn_s : o.turn_s);
    double hold = d.move == AliveMove::Flinch ? o.flinch_hold_s : draw_from(rng_, quick ? o.quick_hold_s : i + 1 < d.n ? o.between_hold_s : o.hold_s);
    frame(dd, dur, hold);
  }
  double zero[KILO_JOINT_COUNT] = {};
  frame(zero, d.move == AliveMove::Flinch ? o.flinch_back_s : draw_from(rng_, o.back_s), 0);
  sit_.n_frames = (uint8_t)n;
  sit_.loop_start = 0;
  sit_.loop_end = (uint8_t)(n - 1);
  sit_.repeats = 1;
  sit_.joint_mask = head ? (uint16_t)(kSitMask | (1u << 1)) : kSitMask;
  sit_.flags = 0;
  sit_.end_posture = KILO_POSTURE_SIT;
  sit_.exp_roll = 0;
  sit_.exp_pitch = 0;
  sit_.stop_ticks = 0;
}

void SmallMaker::plan_sit(const state::Body& model, AliveMove m, double scale) {
  const SitMoveDef* d = sit_move_def(m);
  if (d == nullptr) d = sit_move_def(AliveMove::Tail);  // a standing move: a tail flick
  bool mirror = d->sided && rng_.random() < 0.5;
  build_sit(model, *d, draw_from(rng_, model.numbers.loops.idle_sit.*d->size) * scale, mirror, false);
}

SmallMaker::SmallMaker() {
  sit_.name = "alive_sit";
  sit_.legacy = "";
  sit_.frames = sit_frames_;
  stand_.name = "alive_stand";
  stand_.legacy = "";
  stand_.frames = stand_frames_;
}

engine::PlanState SmallMaker::begin(const state::Body& model, const engine::MakeAsk& a) {
  AliveMove m = AliveMove::kCount;
  for (int i = 0; i < (int)AliveMove::kCount; i++)
    if (str_eq(alive_move_name((AliveMove)i), a.name)) m = (AliveMove)i;
  if (m == AliveMove::kCount || !engine::stands_or_sits(a.from)) return failed(engine::NotMade(KILO_NOT_MADE_NO_SUCH_MOVE));
  rng_ = SeededRandom(a.seed);
  const bool standing = a.from.in(KILO_POSTURE_STAND);
  if (standing)
    plan_stand(model, m, a.share, (double)a.from.at.joint[0] / 16 - kStand[0], (double)a.from.at.joint[1] / 16 - kStand[1]);
  else if (m == AliveMove::Flinch)
    build_sit(model, *sit_move_def(m), (model.numbers.loops.idle_sit.*sit_move_def(m)->size)[1], false, true);
  else
    plan_sit(model, m, a.share);
  const tricks::Trick& t = standing ? stand_ : sit_;
  const char* problem = tricks::trick_problem(t);
  return problem == nullptr ? made(t) : failed(engine::NotMade(KILO_NOT_MADE_BAD_TRICK, problem));
}

// A small move asked of its maker, from the posture and the head he holds; the dice go on from where it left them.
engine::PlanState Alive::make_small(AliveMove m, bool standing, double scale, request::Asker who) {
  engine::MakeAsk a;
  a.maker = KILO_MOVE_MAKER_SMALL;
  a.asker = (uint8_t)who;
  a.name = alive_move_name(m);
  a.from = standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT;
  if (standing) {
    a.from.at.joint[0] = (int16_t)d_iround((kStand[0] + head_pan_) * 16);
    a.from.at.joint[1] = (int16_t)d_iround((kStand[1] + head_tilt_) * 16);
  }
  a.share = (planner::real)scale;
  a.seed = rng_.state();
  const engine::PlanState s = req_.makers().begin(&a, &small_);
  rng_ = small_.dice();
  return s;
}

// A small move drawn: predicted on the one model (engine/predict.h, as the player will predict it) before it
// is played. The layer draws only what the model allows (the player would refuse what tips him) and keeps a
// small move small: one it says tips him, or rocks him (a topple past the posture moves' change.drop_max_mm, a corner
// in another stance), is drawn again, smaller (half the body's share each time), and after three tries none
// plays this time.
void Alive::draw(AliveMove m, bool standing, double now) {
  drawn_move_ = m;
  drawn_standing_ = standing;
  if (make_small(m, standing, drawn_scale_) != engine::PlanState::Ready) {
    drawn_scale_ = 1.0;
    play_move(m, now, standing);  // (says why there is none)
    return;
  }
  foresee_.id++;
  foresee_.trick = small_.trick();
  foresee_.known = engine::posture_moment(standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT, &foresee_.from);
  foresee_.steps = 0;
  req_.stages().run<streams::MovePredict>(foresee_.id, 0, &pred_, foresee_);
  drawn_ = pred_.state() != engine::PlanState::Failed;
  if (!drawn_) {  // (no prediction to be had: the player predicts it and decides)
    drawn_scale_ = 1.0;
    play_move(m, now, standing);
    return;
  }
  check_drawn(now);
}

void Alive::check_drawn(double now) {
  if (pred_.state() == engine::PlanState::Planning) {
    foresee_.steps = engine::slice_left();
    req_.stages().run<streams::MovePredict>(foresee_.id, 0, &pred_, foresee_);
  }
  const engine::PlanState s = pred_.state();
  if (s == engine::PlanState::Planning) return;
  drawn_ = false;
  const engine::Prediction& pr = pred_.result();
  if (s == engine::PlanState::Ready && (pr.tips || pr.rocks)) {
    redraws_++;
    const char* why = pr.tips ? pr.why : pr.rock_why;
    logf(log_.status(), LogLevel::Info, "alive: %s (%s) drawn again smaller: the model says it %s him (%s)",
         alive_move_name(drawn_move_), drawn_standing_ ? "standing" : "sitting", pr.tips ? "tips" : "rocks",
         why != nullptr ? why : "?");
    if (drawn_scale_ > n_.redraw_least) {
      drawn_scale_ *= n_.redraw_share;
      draw(drawn_move_, drawn_standing_, now);
      return;
    }
    drawn_scale_ = 1.0;
    last_ = drawn_move_;
    next_at_ = now + rng_.uniform(n_.sit_pause_min_s, n_.sit_pause_max_s);  // none this time
    return;
  }
  drawn_scale_ = 1.0;
  play_move(drawn_move_, now, drawn_standing_);
}

bool Alive::flinch(request::Asker who) {
  if (owner_.playing()) return false;
  make_small(AliveMove::Flinch, false, 1, who);
  const char* why = ask_play(who);
  if (play_ == 0) {
    sit_failures_++;
    logf(log_, LogLevel::Warn, "alive: flinch not played: %s", why);
    return false;
  }
  last_ = AliveMove::Flinch;
  moves_++;
  counts_[(int)AliveMove::Flinch]++;
  uint32_t ticks = 0;
  tricks::total_ticks(small_.sitting(), tricks::kSpeedUnity, &ticks);
  if (held_ == intent::State::Sitting) next_at_ = next_at_ > 0 ? next_at_ + ticks * kTickS : 0;
  logf(log_.status(), LogLevel::Info, "alive: flinch (leaning back, %u ticks)", (unsigned)ticks);
  return true;
}

// The sitting looks: the head to somewhere new every sit_look_min_s to sit_look_max_s (SET_HEAD; the tree's own
// looks come in between and are as good).
void Alive::sit_look(double now) {
  if (now < look_at_) return;
  double pan = rng_.uniform(-n_.sit_look_pan_deg, n_.sit_look_pan_deg);
  double tilt = rng_.uniform(n_.sit_look_tilt_lo_deg, n_.sit_look_tilt_hi_deg);
  if (rng_.random() < n_.sit_look_ahead_chance) pan = 0;  // back to straight ahead now and then
  look_at_ = now + rng_.uniform(n_.sit_look_min_s, n_.sit_look_max_s);
  if (client_look(link_, pan, tilt)) {
    looked_ = true;
    looks_++;
  }
}

// The small move made last asked of the player; play_ 0: why it does not play.
const char* Alive::ask_play(request::Asker who) {
  play_ = 0;
  if (small_.trick() == nullptr) return small_.why();
  const request::Answer a = req_.ask(request::Request::small_move(who, *small_.trick()));
  play_ = a.id;
  return a.detail;
}

// ... and the next after it and a pause.
bool Alive::play_move(AliveMove m, double now, bool standing) {
  const tricks::Trick& t = standing ? small_.standing() : small_.sitting();
  const char* why = ask_play(request::Asker::Idle);
  uint32_t ticks = 0;
  tricks::total_ticks(t, tricks::kSpeedUnity, &ticks);
  double pause = standing ? rng_.uniform(n_.stand_pause_min_s, n_.stand_pause_max_s)
                 : rng_.random() < n_.sit_rest_chance ? rng_.uniform(n_.sit_rest_min_s, n_.sit_rest_max_s)
                                                  : rng_.uniform(n_.sit_pause_min_s, n_.sit_pause_max_s);
  next_at_ = now + ticks * kTickS + pause;
  last_ = m;
  if (play_ == 0) {
    sit_failures_++;
    logf(log_, LogLevel::Warn, "alive: %s (%s) not played: %s", alive_move_name(m), standing ? "standing" : "sitting", why);
    return false;
  }
  moves_++;
  counts_[(int)m]++;
  if (standing)
    logf(log_.status(), LogLevel::Info,
         "alive: %s (standing, %u frames, %u ticks; the body pitch %d roll %d lower %d forward %d, tenths)",
         alive_move_name(m), (unsigned)t.n_frames, (unsigned)ticks, d_iround(small_.pose().pitch * 10),
         d_iround(small_.pose().roll * 10), d_iround(-small_.pose().dh * 10), d_iround(small_.pose().xs * 10));
  else
    logf(log_.status(), LogLevel::Info, "alive: %s (sitting, %u frames, %u ticks)", alive_move_name(m),
         (unsigned)t.n_frames, (unsigned)ticks);
  return true;
}

void Alive::poll(double now, Mode mode, bool moving, bool calm, double head_pan, double head_tilt, uint8_t asked,
                 const state::Sensed& sensed) {
  const uint8_t where = sensed.where();
  head_pan_ = head_pan;
  head_tilt_ = head_tilt;
  if (mode != mode_) {  // another mode: what plays of ours stops, the layer starts again
    if (held_ != intent::State::Unknown) leave();
    mode_ = mode;
  }
  if (mode == Mode::Off) {  // the runner stopped (or a laptop client holds the body), nor idle standing
    drop_asked("the random mode stopped", false);
    trick_at_ = 0;
    making_k_ = -1;
    maker_.release(ticket_);  // a trick being made for it: not wanted
    ticket_ = 0;
    return;
  }
  bool random = mode == Mode::Random;
  if (!random) {
    drop_asked("the random mode stopped", false);
    calm = true;
  }
  if (pending_ && now - pending_at_ > n_.trick_wait_s && (held_ == intent::State::Unknown || !calm || moving)) {
    char why[48];
    format(why, sizeof why, "not sitting or standing in %d s", (int)n_.trick_wait_s);
    drop_asked(why, true);
  }
  if (moving || !calm) {  // a posture move or a walk under way, or the tree naps, greets, startles: wait
    if (held_ != intent::State::Unknown) leave();
    return;
  }
  intent::State v = wanted(asked, where);
  if (!random && v == intent::State::Sitting) v = intent::State::Unknown;  // idle: standing only
  if (v != held_) {
    if (held_ != intent::State::Unknown) leave();
    if (v == intent::State::Unknown) return;
    enter(v, now);
  }
  if (held_ == intent::State::Unknown) return;  // no posture held to move from: nothing
  const BodyState& b = link_.state();
  bool idle = b.has_telemetry && b.telemetry.mode == KILO_MODE_IDLE;
  // held or pushed off the posture he plays nothing by himself; a trick asked for plays
  const bool free = sensed.as_held(held_);
  if (held_ == intent::State::Standing) {
    if (owner_.playing() || !idle) return;
    if (!ready(where, KILO_POSTURE_STAND)) return;
    if (random && (pending_ || free) && ((pending_ && now >= entered_ + n_.trick_settle_s) || now >= next_at_) && trick_due(now) &&
        play_trick(now))
      return;
    if (making_k_ >= 0 || !free) return;  // the trick due is being made: nothing else meanwhile
    if (drawn_) {
      check_drawn(now);
      return;
    }
    if (now < next_at_) return;
    draw(pick(true), true, now);
    return;
  }
  // sitting: a move is a trick; the next waits for it and the pause; the head looks around meanwhile
  if (b.has_telemetry && (b.telemetry.mode == KILO_MODE_IDLE || b.telemetry.mode == KILO_MODE_STREAM)) sit_look(now);
  if (owner_.playing() || !idle) return;
  if (!ready(where, KILO_POSTURE_SIT)) return;
  if ((pending_ || free) && ((pending_ && now >= entered_ + n_.trick_settle_s) || now >= next_at_) && trick_due(now) && play_trick(now)) return;
  if (making_k_ >= 0 || !free) return;  // the trick due is being made: nothing else meanwhile
  if (drawn_) {
    check_drawn(now);
    return;
  }
  if (now < next_at_) return;
  draw(pick(false), false, now);
}

void Alive::metrics_line(char* out, uint32_t n) const {
  uint32_t len = format(out, n, "alive: moves=%u looks=%u sit_failures=%u redraws=%u tricks=%u trick_failures=%u",
                        (unsigned)moves_, (unsigned)looks_, (unsigned)sit_failures_, (unsigned)redraws_, (unsigned)tricks_,
                        (unsigned)trick_failures_);
  for (int i = 0; i < (int)AliveMove::kCount; i++)
    if (counts_[i] != 0) len += format(out + len, n - len, " %s=%u", alive_move_name((AliveMove)i), (unsigned)counts_[i]);
}

}  // namespace behaviour
}  // namespace kilo
