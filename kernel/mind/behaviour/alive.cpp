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

constexpr double kSettleS = 1.2;        // after the posture is latched, before the first move
constexpr double kStandPauseMinS = 2.0, kStandPauseMaxS = 6.0;  // standing: between two moves (calm)
// sitting (livelier, 2026-11-19): mostly short pauses, now and then a longer rest
constexpr double kSitPauseMinS = 0.3, kSitPauseMaxS = 2.0, kSitRestChance = 0.2, kSitRestMinS = 3.0, kSitRestMaxS = 5.0;
constexpr double kLookMinS = 0.8, kLookMaxS = 3.0;  // sitting: a new look this often
constexpr double kSitLookPanDeg = 45;               // ... this far to each side
constexpr double kSitLookTiltLo = -32, kSitLookTiltHi = -5;  // ... around SIT's -20 (- = down)
// SIT as the body holds it (body/src/core/posture.cpp; the rear shoulders' -90 clamped to their -80 limit),
// canonical order: pan, tilt, tail, shoulders LF RF RB LB, knees LF RF RB LB.
const int8_t kSit[KILO_JOINT_COUNT] = {10, -20, -60, 30, 30, -80, -80, 60, 60, 45, 45};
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

Alive::Alive(SerialLink& link, tricks::TrickPlayer& player, LogRing& log, uint64_t seed, const Personality& personality)
    : link_(link), player_(player), log_(log), rng_(seed ^ 0xA11FEull), pers_(personality),
      trick_rng_(seed ^ 0x7121CC5ull) {
  trick_.name = "alive_sit";
  trick_.legacy = "";
  trick_.frames = frames_;
  stand_.name = "alive_stand";
  stand_.legacy = "";
  stand_.frames = stand_frames_;
  for (int k = 0; k < pers_.n_alive_tricks; k++) has_stretch_ = has_stretch_ || str_eq(pers_.alive_tricks[k], "stretch");
  skills_.set_log(&log_);
}

Alive::Variant Alive::wanted() const {
  // a move or a trick of ours to its end (the player clears the posture goal while it plays, and latches its
  // end posture after)
  if (player_.busy() && player_.trick() == &trick_) return Variant::Sit;  // (the flinch too)
  if (player_.busy() && player_.trick() == &stand_) return Variant::Stand;
  if (trick_playing()) return variant_;
  const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
  uint8_t code = g != nullptr ? g->payload[1] : 0;
  // a trick that ended cleared the goal: the body holds its end posture (Mind::still() reads it the same way)
  if (g == nullptr && player_.trick() != nullptr && player_.result().state == tricks::PlayState::Done)
    code = player_.trick()->end_posture;
  if (code == KILO_POSTURE_STAND) return Variant::Stand;
  if (code == KILO_POSTURE_SIT) return Variant::Sit;
  return Variant::None;
}

// Settled in the posture by the state estimate, or our own move before ended where it began.
bool Alive::ready(uint8_t where, uint8_t posture) const {
  if (where == posture) return true;
  const tricks::PlayResult& r = player_.result();
  const tricks::Trick* t = player_.trick();
  bool ours = t == &trick_ || t == &stand_ || (lib_ != nullptr && t == lib_);
  return ours && t->end_posture == posture && r.state == tricks::PlayState::Done && r.reason == tricks::kDone &&
         (r.play == play_ || r.play == lib_play_);
}

void Alive::enter(Variant v, double now) {
  variant_ = v;
  entered_ = now;
  next_at_ = now + kSettleS + rng_.uniform(0, 2.0);
  if (trick_at_ == 0 && pers_.n_alive_tricks > 0 && pers_.alive_trick_every_s > 0)
    trick_at_ = now + pers_.alive_trick_every_s * trick_rng_.uniform(0.5, 1.5);
  if (v == Variant::Stand) {
    logf(log_, LogLevel::Info, "alive: standing (%s)", mode_ == Mode::Random ? "the random mode" : "idle");
  } else if (v == Variant::Sit) {
    next_at_ = now + 0.6 + rng_.uniform(0, 1.0);  // sitting: the first move soon
    look_at_ = now + rng_.uniform(0.3, 1.5);
    logf(log_, LogLevel::Info, "alive: sitting");
  }
}

void Alive::stop() {
  if (looked_) client_look(link_, 0, 0);  // the sitting looks: the head back to straight ahead
  looked_ = false;
  drawn_ = false;  // a move drawn, not yet played: not played
  drawn_scale_ = 1.0;
  if (move_playing() || trick_playing()) player_.stop();
  variant_ = Variant::None;
}

// ---- the tricks: every one the engine's, from the pose he holds and back to it -------------------

bool Alive::trick_playing() const {
  return lib_ != nullptr && player_.busy() && player_.trick() == lib_ && player_.result().play == lib_play_;
}

const char* Alive::trick_name(int k) const {
  if (k < 0) return "";
  return k < pers_.n_alive_tricks ? pers_.alive_tricks[k] : engine::kSkills[k - pers_.n_alive_tricks].name;
}

// The original firmware's tricks the random mode draws from (docs/tricks.md): every one the model passes
// (engine/skill.h Skills::allowed), but those on a key and those the personality has its own version of.
// Each is made from the posture he holds (sitting or standing) and comes back to it.
bool Alive::in_pool(int skill) const {
  if (!skills_.allowed(skill)) return false;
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

void Alive::drop_asked(const char* why) {
  if (!pending_ && !queued_) return;
  logf(log_, LogLevel::Info, "alive: the trick%s asked for %s dropped (%s)", queued_ ? "s" : "", queued_ ? "are" : "is",
       why);
  pending_ = queued_ = false;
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
    format(what_, sizeof what_, "random mode: %s after the %s asked for", trick_name(queued_k_),
           trick_name(pending_k_));
    *what = what_;
    return true;
  }
  pending_k_ = pick_trick(last_trick_);
  pending_ = true;
  pending_at_ = now;
  const char* name = trick_name(pending_k_);
  if (playing)
    format(what_, sizeof what_, "random mode: %s after the %s playing", name, last_trick());
  else if (player_.busy())
    format(what_, sizeof what_, "random mode: %s after the move playing", name);
  else if (variant_ == Variant::None)
    format(what_, sizeof what_, "random mode: %s once he sits or stands for it", name);
  else
    format(what_, sizeof what_, "random mode: %s now", name);
  *what = what_;
  return true;
}

// The engine's stretch as the personality asks for it, from STAND or SIT.
engine::StretchGoal Alive::stretch_goal(bool standing) const {
  double speed = d_clamp(pers_.alive_trick_speed > 0 ? pers_.alive_trick_speed : 1.0, 0.25, 3.98);
  engine::StretchGoal sg;
  sg.from = standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT;
  sg.tempo = (planner::real)d_clamp(speed, (double)engine::kStretchTempoMin, (double)engine::kStretchTempoMax);
  return sg;
}

// Plays the trick asked for or due: its variant for the pose held. False: none played (or, making_k_ set,
// its stretch is still being made).
bool Alive::play_trick(double now) {
  int k = pending_ ? pending_k_ : making_k_ >= 0 ? making_k_ : pick_trick(last_trick_);
  making_k_ = -1;
  // one of the original's (engine/skill.h; the personality's sniff and check_around too): made when drawn
  const bool skill = k >= pers_.n_alive_tricks || (k >= 0 && engine::find_skill(trick_name(k)) >= 0);
  const uint8_t at = variant_ == Variant::Sit ? KILO_POSTURE_SIT : KILO_POSTURE_STAND;  // from the pose held, back to it
  if (skill && skills_.ask(model_, trick_name(k), engine::Use::Random, at) == engine::PlanState::Planning) {
    making_k_ = k;  // made a slice a loop pass, as the stretch
    return false;
  }
  if (k >= 0 && str_eq(trick_name(k), "stretch") &&
      stretch_.ask(model_, stretch_goal(variant_ == Variant::Stand)) == engine::PlanState::Planning) {
    // the engine's stretch is made a slice a loop pass (engine/work.h; poll() goes on with it); the trick
    // stays due, and nothing else starts meanwhile
    making_k_ = k;
    return false;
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
  bool standing = variant_ == Variant::Stand;
  double speed = d_clamp(pers_.alive_trick_speed > 0 ? pers_.alive_trick_speed : 1.0, 0.25, 3.98);
  uint8_t q6 = (uint8_t)d_clamp((double)d_iround(speed * tricks::kSpeedUnity), tricks::kSpeedMin, 255);
  const char* why = "no such move in the engine";
  const tricks::Trick* t = nullptr;
  bool mirror = false;
  if (skill) {
    // the original's, as the model made it: from its posture (the one he holds) and back, at its own pace
    if (skills_.state() == engine::PlanState::Ready && str_eq(skills_.trick().name, name) &&
        skills_.trick().end_posture == (standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT))
      t = &skills_.trick();
    else if (skills_.state() == engine::PlanState::Ready &&
             skills_.ask(model_, name, engine::Use::Random, standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT) ==
                 engine::PlanState::Planning) {
      making_k_ = k;  // made for the other posture (he stood up or sat down meanwhile): made again for this one
      asked_playing_ = false;
      return false;
    } else if (skills_.state() == engine::PlanState::Ready)
      why = "made from the other posture";
    else why = skills_.why() != nullptr ? skills_.why() : "not made";
    q6 = tricks::kSpeedUnity;
  } else if (str_eq(pers_.alive_tricks[k], "wash_face")) {
    // the face wash is the engine's (engine/paw.h): a front paw lifted on three feet, made from the body
    // model at the personality's pace, the side and the strokes drawn; sitting, he stands up for it
    // first and sits back down after
    engine::PawGoal pg;
    pg.from = standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT;
    pg.tempo = (planner::real)d_clamp(speed, (double)engine::kPawTempoMin, (double)engine::kPawTempoMax);
    pg.strokes = 2 + (int)(trick_rng_.random() * 3) % 3;
    mirror = trick_rng_.random() < 0.5;
    if (paw_.build(model_, pg)) t = &paw_.trick();
    else why = paw_.why();
    q6 = tricks::kSpeedUnity;  // the tempo is in its frames
  } else if (str_eq(pers_.alive_tricks[k], "pee")) {
    // the pee is the engine's (engine/pee.h): the weight onto three feet first, then a hind leg lifted,
    // held, the tail twitching, back; from the pose he holds (sitting: up to standing and back), the
    // leg and the twitches drawn, at the personality's pace
    engine::PeeGoal eg;
    eg.tempo = (planner::real)d_clamp(speed, (double)engine::kPeeTempoMin, (double)engine::kPeeTempoMax);
    eg.twitches = 1 + (int)(trick_rng_.random() * 3) % 3;
    eg.from = standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT;
    mirror = trick_rng_.random() < 0.5;
    if (pee_.build(model_, eg)) t = &pee_.trick();
    else why = pee_.why();
    q6 = tricks::kSpeedUnity;
  } else if (str_eq(pers_.alive_tricks[k], "stretch")) {
    // the stretch is the engine's (engine/stretch.h): front down, rear up, held, the rear's shake, back,
    // made from the body model at the personality's pace, from the pose he holds
    // (made ahead by warm(), or above over the passes before: ready now)
    if (stretch_.ask(model_, stretch_goal(standing)) == engine::PlanState::Ready) t = &stretch_.trick();
    else why = stretch_.why();
    q6 = tricks::kSpeedUnity;
  }
  uint32_t play = t != nullptr ? player_.start(*t, mirror, q6, &why) : 0;
  last_trick_ = k;
  if (play == 0) {
    trick_failures_++;
    trick_at_ = every > 0 ? now + every * trick_rng_.uniform(0.5, 1.5) : 0;
    logf(log_, LogLevel::Warn, "alive: trick %s not played: %s", name, why != nullptr ? why : "?");
    return false;
  }
  lib_ = t;
  lib_play_ = play;
  tricks_++;
  uint32_t ticks = 0;
  tricks::total_ticks(*t, q6, &ticks);
  double end = now + ticks * kTickS;
  trick_at_ = every > 0 ? end + every * trick_rng_.uniform(0.5, 1.5) : 0;
  next_at_ = end + (standing ? trick_rng_.uniform(kStandPauseMinS, kStandPauseMaxS)
                              : trick_rng_.uniform(kSitPauseMinS, kSitPauseMaxS));
  logf(log_.status(), LogLevel::Info, "alive: trick %s (%s, %u ticks at %u/64%s)", trick_name(k),
       standing ? "standing" : "sitting", (unsigned)ticks, (unsigned)q6, asked ? ", asked for" : "");
  return true;
}

void Alive::leave() { stop(); }

AliveMove Alive::pick(bool standing) {
  // weights: shift, lean, height, dip, sway, look, stretch, hips, tail, paw, shrug, flinch (the guard's only),
  // glance, scan, cock, wave, twitch, tail_side. Standing (the owner, 2026-12-06: "I would rather have his
  // head and tail shift. Body just a little"): mostly the head (looks, glances, a slow scan, a cock of the
  // head) and the tail (a swish, a slow wave, a twitch, held to a side); a body move about one in six, and
  // it carries a look with it (plan_stand).
  static const double kStandW[] = {1.0, 0.6, 0.3, 0.3, 0.4, 3.0, 0.3, 0, 2.0, 0, 0, 0, 2.5, 2.0, 1.5, 2.0, 1.5, 1.0};
  static const double kSitW[] = {3, 2.5, 0, 2, 2, 0, 1, 1.5, 3, 1.5, 1.5, 0, 0, 0, 0, 0, 0, 0};
  static_assert(sizeof kStandW / sizeof kStandW[0] == (int)AliveMove::kCount, "a weight for every move");
  static_assert(sizeof kSitW / sizeof kSitW[0] == (int)AliveMove::kCount, "a weight for every move");
  const double* w = standing ? kStandW : kSitW;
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
const int8_t kStand[KILO_JOINT_COUNT] = {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30};
// legs and tail (legacy slots 2, 8-15); the head (0, 1) too for a look
constexpr uint16_t kStandMask = (1u << 2) | 0xFF00u;

double leg_sigma(int leg) { return planner::kFront[leg] ? 1.0 : -1.0; }
int floor_i(double v) {
  int i = (int)v;
  return (double)i > v ? i - 1 : i;
}

// The foot of a leg at whole-degree joint angles (the frames' resolution), body frame (x, z down).
void foot_at(const planner::BodyModel& m, int leg, int sh, int kn, double* x, double* z) {
  planner::real fx, fz;
  m.fk(planner::radians((planner::real)-sh), planner::radians((planner::real)(leg_sigma(leg) * 90 - kn)), &fx, &fz);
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
    planner::real t1, t2;
    m.ik(leg, xs[leg], zs[leg], &t1, &t2);
    double sh = -(double)planner::degrees(t1), kn = -((double)planner::degrees(t2) - leg_sigma(leg) * 90);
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

// A standing pose the layer may take: the feet in reach, the centre of mass kStandMarginMm inside the four
// feet, no leg servo past what a light move asks of the battery (the model's rest and its loads).
bool Alive::stand_fits(const BodyPose& p) const {
  double a[KILO_JOINT_COUNT];
  if (!stand_legs(model_, p, a)) return false;
  planner::real xs[planner::kLegs], zs[planner::kLegs];
  engine::Joints j;
  for (int k = 0; k < (int)KILO_JOINT_COUNT; k++) j.a[k] = (planner::real)a[k];
  for (int leg = 0; leg < planner::kLegs; leg++) {
    double x, z;
    foot_at(model_, leg, (int)a[3 + leg], (int)a[7 + leg], &x, &z);
    xs[leg] = (planner::real)x;
    zs[leg] = (planner::real)z;
  }
  if ((double)planner::stability(model_, xs, zs, 0xF, (planner::real)p.pitch, (planner::real)p.roll) < kStandMarginMm)
    return false;
  engine::Rest r = engine::rest(model_, engine::Servos::Reseated, j);
  if ((r.contacts & engine::kFeet) != engine::kFeet && engine::support_margin(model_, engine::Servos::Reseated, j, r) <
                                                          (planner::real)kStandMarginMm)
    return false;
  return (double)engine::worst_load(model_, engine::Servos::Reseated, j, r).kgcm <= KILO_BATTERY_MOVE_LIGHT_KGCM;
}

// A standing move: up to five keyframes off STAND, then STAND again. Every move carries the head and the
// tail (the joint mask has them): the head starts and ends where a SET_HEAD hold has it (head_pan_,
// head_tilt_), the tail at STAND's. The head's and the tail's moves are most of them; a head move has the
// tail with it now and then (at once, or after it, as a cat does), a tail move a look, and the rare body
// move (a weight shift, a lean, a dip ...) always a look. The body's poses are small and scaled down until
// they fit (stand_fits); scale: the body's share as drawn (poll() draws again smaller when the model says
// it tips him).
void Alive::plan_stand(AliveMove m, double scale) {
  const double side = rng_.random() < 0.5 ? -1 : 1;
  struct F {
    BodyPose p;
    double pan, tilt, tail, dur, hold;
    bool head, tl;  // this frame sets the head / the tail (else they stay where the frame before had them)
  };
  F f[kMaxSteps];
  int n = 0;
  auto add = [&](double d, double h) -> F* {
    if (n >= kMaxSteps - 1) return nullptr;
    f[n] = {{0, 0, 0, 0}, 0, 0, 0, d, h, false, false};
    return &f[n++];
  };
  auto look = [&](F* k, double s, double pan_lo, double pan_hi) {
    if (k == nullptr) return;
    k->head = true;
    k->pan = s * rng_.uniform(pan_lo, pan_hi);
    k->tilt = rng_.uniform(kLookTiltLoDeg, kLookTiltHiDeg);
  };
  auto tail_at = [&](F* k, double deg) {
    if (k == nullptr) return;
    k->tl = true;
    k->tail = d_clamp(deg, -kTailSideDeg, kTailSideDeg);
  };
  // a tail swish over the frames from `from` on: one way, the other, as a cat's while it looks
  auto swish_along = [&](int from) {
    double a = rng_.uniform(12, 28), sd = rng_.random() < 0.5 ? -1 : 1;
    for (int i = from; i < n; i++, sd = -sd) tail_at(&f[i], sd * a);
  };
  const bool body = !head_move(m) && !tail_move(m);
  switch (m) {
    case AliveMove::Look: {  // the head turned and tilted, held; now and then the other way too
      look(add(rng_.uniform(0.8, 1.4), rng_.uniform(1.0, 2.5)), side, 15, kLookPanDeg);
      if (rng_.random() < 0.4) look(add(rng_.uniform(1.2, 2.0), rng_.uniform(1.0, 2.0)), -side, 15, kLookPanDeg);
      break;
    }
    case AliveMove::Glance: {  // a quick look to a side, a moment, back
      F* k = add(rng_.uniform(0.25, 0.45), rng_.uniform(0.4, 1.2));
      look(k, side, 25, kLookPanDeg);
      if (k != nullptr) k->tilt = rng_.uniform(-8, 12);
      break;
    }
    case AliveMove::Scan: {  // a slow scan from one side to the other
      double tilt = rng_.uniform(-8, 10);
      F* k = add(rng_.uniform(1.0, 1.6), rng_.uniform(0.2, 0.6));
      look(k, side, 30, kLookPanDeg);
      if (k != nullptr) k->tilt = tilt;
      k = add(rng_.uniform(2.5, 3.5), rng_.uniform(0.4, 1.0));
      look(k, -side, 30, kLookPanDeg);
      if (k != nullptr) k->tilt = tilt + rng_.uniform(-4, 4);
      break;
    }
    case AliveMove::Cock: {  // the head up (or down) a little to one side, held, as at a sound
      F* k = add(rng_.uniform(0.6, 1.0), rng_.uniform(1.0, 2.2));
      look(k, side, 5, 20);
      if (k != nullptr) k->tilt = rng_.random() < 0.7 ? rng_.uniform(8, kLookTiltHiDeg) : rng_.uniform(kLookTiltLoDeg, -8);
      break;
    }
    case AliveMove::Tail: {  // a swish: one way, the other, a little back
      double a = rng_.uniform(18, 35);
      tail_at(add(rng_.uniform(0.3, 0.6), rng_.uniform(0.05, 0.3)), side * a);
      tail_at(add(rng_.uniform(0.3, 0.6), rng_.uniform(0.05, 0.3)), -side * a);
      tail_at(add(rng_.uniform(0.3, 0.6), rng_.uniform(0.05, 0.3)), side * a * 0.6);
      break;
    }
    case AliveMove::Wave: {  // a slow wave, side to side, dying away
      double a = rng_.uniform(20, kTailSideDeg);
      for (int i = 0; i < 4; i++)
        tail_at(add(rng_.uniform(0.8, 1.3), 0.1), (i % 2 == 0 ? side : -side) * a * (1 - 0.15 * i));
      break;
    }
    case AliveMove::Twitch: {  // the tail flicks: two quick small ones
      double a = rng_.uniform(10, 18);
      tail_at(add(rng_.uniform(0.12, 0.2), 0.05), side * a);
      tail_at(add(rng_.uniform(0.12, 0.2), rng_.uniform(0.3, 0.8)), 0);
      tail_at(add(rng_.uniform(0.12, 0.2), 0.05), side * a);
      break;
    }
    case AliveMove::TailSide: {  // the tail laid to one side, held a while
      tail_at(add(rng_.uniform(0.8, 1.4), rng_.uniform(1.5, 3.0)), side * rng_.uniform(25, kTailSideDeg));
      break;
    }
    case AliveMove::Shift: {  // the weight onto one side's feet
      F* k = add(rng_.uniform(1.4, 2.2), rng_.uniform(0.8, 1.8));
      if (k != nullptr) k->p = {0, side * rng_.uniform(1.0, 2.0), 0, 0};
      break;
    }
    case AliveMove::Lean: {  // forward or back over the feet
      F* k = add(rng_.uniform(1.4, 2.2), rng_.uniform(0.8, 1.8));
      if (k != nullptr) k->p = {side * rng_.uniform(0.5, 1.2), 0, 0, side * rng_.uniform(2, 4)};
      break;
    }
    case AliveMove::Height: {  // a little crouch, or up a little
      F* k = add(rng_.uniform(1.4, 2.2), rng_.uniform(0.8, 1.8));
      if (k != nullptr) k->p = {0, 0, side < 0 ? -rng_.uniform(2, 4) : rng_.uniform(1, 2), 0};
      break;
    }
    case AliveMove::Dip: {  // a shoulder dipping
      F* k = add(rng_.uniform(1.4, 2.2), rng_.uniform(0.8, 1.8));
      if (k != nullptr) k->p = {rng_.uniform(1.0, 2.0), side * rng_.uniform(1.0, 1.8), -rng_.uniform(0, 1.5), 0};
      break;
    }
    case AliveMove::Sway: {
      double a = rng_.uniform(1.0, 1.6);
      F* k = add(rng_.uniform(1.5, 2.5), 0.3);
      if (k != nullptr) k->p = {0, side * a, 0, 0};
      k = add(rng_.uniform(2.5, 3.5), 0.3);
      if (k != nullptr) k->p = {0, -side * a, 0, 0};
      break;
    }
    default: {  // Stretch (and any other): nose down, a little lower, held
      F* k = add(rng_.uniform(2.0, 3.0), rng_.uniform(1.5, 2.5));
      if (k != nullptr) k->p = {rng_.uniform(2.0, 3.0), 0, -rng_.uniform(2, 3), -rng_.uniform(2, 3)};
      break;
    }
  }
  // the companions: a body move always looks (toward the side it shifts to), often swishes too; a head move
  // has the tail now and then, with it or after it; a tail move a look now and then
  if (body) {
    for (int i = 0; i < n; i++) look(&f[i], i % 2 == 0 ? side : -side, 10, kLookPanDeg);
    if (rng_.random() < 0.5) swish_along(0);
  } else if (head_move(m)) {
    double r = rng_.random();
    if (r < 0.45) {
      swish_along(0);  // the tail with the look
    } else if (r < 0.7) {  // the tail after it
      double a = rng_.uniform(15, 30);
      tail_at(add(rng_.uniform(0.35, 0.6), 0.1), side * a);
      tail_at(add(rng_.uniform(0.35, 0.6), 0.1), -side * a * 0.7);
    }
  } else if (rng_.random() < 0.45) {
    look(&f[0], side, 15, kLookPanDeg);
  }
  stand_pose_ = {0, 0, 0, 0};
  for (int i = 0; i < n; i++) {
    BodyPose& p = f[i].p;
    p = {p.pitch * scale, p.roll * scale, p.dh * scale, p.xs * scale};
    for (int k = 0; k < 4 && !stand_fits(p); k++) p = {p.pitch / 2, p.roll / 2, p.dh / 2, p.xs / 2};
    if (!stand_fits(p)) p = {0, 0, 0, 0};
    if (d_fabs(p.pitch) + d_fabs(p.roll) + d_fabs(p.dh) + d_fabs(p.xs) >
        d_fabs(stand_pose_.pitch) + d_fabs(stand_pose_.roll) + d_fabs(stand_pose_.dh) + d_fabs(stand_pose_.xs))
      stand_pose_ = p;
  }
  f[n++] = {{0, 0, 0, 0}, 0, 0, 0, rng_.uniform(1.0, 1.8), 0, true, true};  // back to STAND, the head to its hold
  double pan = head_pan_, tilt = head_tilt_, tail = 0;
  for (int i = 0; i < n; i++) {
    tricks::Keyframe& kf = stand_frames_[i];
    mem_zero(&kf, sizeof kf);
    kf.dur = (uint8_t)d_clamp(f[i].dur * kTicksPerS, 1, 255);
    kf.hold = (uint8_t)d_clamp(f[i].hold * kTicksPerS, 0, 255);
    kf.flags = tricks::kCosine;
    double a[KILO_JOINT_COUNT];
    stand_legs(model_, f[i].p, a);
    for (int k = 3; k < (int)KILO_JOINT_COUNT; k++) kf.ang[k] = (int8_t)d_iround(a[k]);
    if (i == n - 1) {
      pan = head_pan_;
      tilt = head_tilt_;
      tail = 0;
    } else {
      if (f[i].head) pan = f[i].pan, tilt = f[i].tilt;
      if (f[i].tl) tail = f[i].tail;
    }
    kf.ang[0] = (int8_t)d_iround(kStand[0] + d_clamp(pan, -kLookPanDeg, kLookPanDeg));
    kf.ang[1] = (int8_t)d_iround(kStand[1] + d_clamp(tilt, kLookTiltLoDeg, kLookTiltHiDeg));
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

// The sitting moves (2026-11-19, the owner: "he doesn't move nearly enough in the sitting
// position"). Each is up to three keyframes off SIT and then back to it; a frame's change of each
// joint is its percentage of the move's amplitude a (degrees, drawn from a_lo..a_hi), in the
// canonical order: pan, tilt, tail, shoulders LF RF RB LB, knees LF RF RB LB. A sided move is
// mirrored half the time (LF <-> RF, RB <-> LB, the tail negated). The head stays the tree's
// (pan and tilt 0 here; the sitting looks are SET_HEAD, sit_look()), except in the flinch.
// mind/tests/test_alive_sit.py reads this table: every move at its largest amplitude, both sides,
// inside what Kilo's joints reach (the recorded calibration, kilo cal show) and resting on the
// floor with the centre of mass inside the feet (kilo.tricks.stance, the 3-D statics), on Kilo as
// designed (the right hind shoulder recalibrated) and as recorded. Keep it one row a line.
// SIT_MOVES_BEGIN
const SitMoveDef kSitMoves[] = {
    {AliveMove::Shift, "shift", 4, 9, true, 1, {{0, 0, 0, 50, -50, 0, 0, 100, -100, 0, 0}}},
    {AliveMove::Lean, "lean", 5, 12, true, 1, {{0, 0, 0, 100, 100, 0, 0, 0, 0, 0, 0}}},
    {AliveMove::Dip, "dip", 5, 10, true, 1, {{0, 0, 30, 50, 0, 0, 0, 100, 0, 0, 0}}},
    {AliveMove::Sway, "sway", 3, 7, true, 2, {{0, 0, 40, 0, 0, 0, 0, 100, -100, 0, 0}, {0, 0, -40, 0, 0, 0, 0, -100, 100, 0, 0}}},
    {AliveMove::Stretch, "stretch", 8, 14, false, 1, {{0, 0, 100, -100, -100, 0, 0, -100, -100, 0, 0}}},
    {AliveMove::Hips, "hips", 4, 10, false, 1, {{0, 0, 50, 0, 0, 0, 0, 0, 0, -100, -100}}},
    {AliveMove::Tail, "tail", 15, 30, true, 3, {{0, 0, 100, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, -100, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 60, 0, 0, 0, 0, 0, 0, 0, 0}}},
    {AliveMove::Paw, "paw", 20, 28, true, 2, {{0, 0, 30, 0, 0, 0, 0, -30, 30, 0, 0}, {0, 0, 30, 100, 0, 0, 0, -30, 30, 0, 0}}},
    {AliveMove::Shrug, "shrug", 5, 10, false, 2, {{0, 0, 0, 0, 0, 0, 0, 100, 100, 0, 0}, {0, 0, 0, 40, 40, 0, 0, 0, 0, 0, 0}}},
    {AliveMove::Flinch, "flinch", 20, 20, false, 1, {{0, 75, 100, -40, -40, 0, 0, -25, -25, 0, 0}}},
};
// SIT_MOVES_END

const SitMoveDef* sit_move_def(AliveMove m) {
  for (const SitMoveDef& d : kSitMoves)
    if (d.move == m) return &d;
  return nullptr;
}

// Plays d on top of SIT into the trick (frames_, then back to SIT). a: the amplitude, mirror: the
// other side; the frames' timing drawn here (quicker for the tail and the flinch).
void Alive::build_sit(const SitMoveDef& d, double a, bool mirror, bool head) {
  int n = 0;
  auto frame = [&](const double dd[KILO_JOINT_COUNT], double dur_s, double hold_s) {
    tricks::Keyframe& f = frames_[n++];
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
    double dur = d.move == AliveMove::Flinch ? 0.25 : quick ? rng_.uniform(0.25, 0.5) : rng_.uniform(0.5, 1.1);
    double hold = d.move == AliveMove::Flinch ? 0.9 : quick ? rng_.uniform(0.05, 0.3)
                  : i + 1 < d.n ? rng_.uniform(0.2, 0.6) : rng_.uniform(0.3, 1.4);
    frame(dd, dur, hold);
  }
  double zero[KILO_JOINT_COUNT] = {};
  frame(zero, d.move == AliveMove::Flinch ? 1.0 : rng_.uniform(0.6, 1.2), 0);
  trick_.n_frames = (uint8_t)n;
  trick_.loop_start = 0;
  trick_.loop_end = (uint8_t)(n - 1);
  trick_.repeats = 1;
  trick_.joint_mask = head ? (uint16_t)(kSitMask | (1u << 1)) : kSitMask;
  trick_.flags = 0;
  trick_.end_posture = KILO_POSTURE_SIT;
  trick_.exp_roll = 0;
  trick_.exp_pitch = 0;
  trick_.stop_ticks = 0;
}

void Alive::plan_sit(AliveMove m, double scale) {
  const SitMoveDef* d = sit_move_def(m);
  if (d == nullptr || m == AliveMove::Flinch) d = sit_move_def(AliveMove::Tail);  // a standing move: a tail flick
  bool mirror = d->sided && rng_.random() < 0.5;
  build_sit(*d, rng_.uniform(d->a_lo, d->a_hi) * scale, mirror, false);
}

// A small move drawn: predicted on the one model (engine/predict.h, as the player will predict it) before it
// is played. Boot 27 (144.1 s): a sitting move the model said tips him (a topple of 6.6 mm against 6) reached
// the player and was refused there; the layer draws only what the model allows: one it says tips him is
// drawn again, smaller (half the body's share each time), and after three tries none plays this time.
void Alive::draw(AliveMove m, bool standing, double now) {
  drawn_move_ = m;
  drawn_standing_ = standing;
  if (standing) plan_stand(m, drawn_scale_);
  else plan_sit(m, drawn_scale_);
  engine::Joints from;
  engine::posture_joints(standing ? KILO_POSTURE_STAND : KILO_POSTURE_SIT, &from);
  drawn_ = pred_.ask(model_, standing ? stand_ : trick_, false, &from) != engine::PlanState::Failed;
  if (!drawn_) {  // (no prediction to be had: the player predicts it and decides)
    drawn_scale_ = 1.0;
    play_move(standing ? stand_ : trick_, m, now, standing);
    return;
  }
  check_drawn(now);
}

void Alive::check_drawn(double now) {
  engine::PlanState s = pred_.state() == engine::PlanState::Planning ? pred_.plan(engine::slice_left()) : pred_.state();
  if (s == engine::PlanState::Planning) return;
  drawn_ = false;
  if (s == engine::PlanState::Ready && pred_.result().tips) {
    redraws_++;
    logf(log_.status(), LogLevel::Info, "alive: %s (%s) drawn again smaller: the model says it tips him (%s)",
         alive_move_name(drawn_move_), drawn_standing_ ? "standing" : "sitting",
         pred_.result().why != nullptr ? pred_.result().why : "?");
    if (drawn_scale_ > 0.2) {
      drawn_scale_ *= 0.5;
      draw(drawn_move_, drawn_standing_, now);
      return;
    }
    drawn_scale_ = 1.0;
    last_ = drawn_move_;
    next_at_ = now + rng_.uniform(kSitPauseMinS, kSitPauseMaxS);  // none this time
    return;
  }
  drawn_scale_ = 1.0;
  play_move(drawn_standing_ ? stand_ : trick_, drawn_move_, now, drawn_standing_);
}

bool Alive::flinch() {
  if (player_.busy()) return false;
  const SitMoveDef* d = sit_move_def(AliveMove::Flinch);
  build_sit(*d, d->a_hi, false, true);
  const char* why = nullptr;
  const char* problem = tricks::trick_problem(trick_);
  play_ = problem == nullptr ? player_.start(trick_, false, tricks::kSpeedUnity, &why) : 0;
  if (play_ == 0) {
    sit_failures_++;
    logf(log_, LogLevel::Warn, "alive: flinch not played: %s", problem != nullptr ? problem : why != nullptr ? why : "?");
    return false;
  }
  last_ = AliveMove::Flinch;
  moves_++;
  counts_[(int)AliveMove::Flinch]++;
  uint32_t ticks = 0;
  tricks::total_ticks(trick_, tricks::kSpeedUnity, &ticks);
  if (variant_ == Variant::Sit) next_at_ = next_at_ > 0 ? next_at_ + ticks * kTickS : 0;
  logf(log_.status(), LogLevel::Info, "alive: flinch (leaning back, %u ticks)", (unsigned)ticks);
  return true;
}

// The sitting looks: the head to somewhere new every kLookMinS..kLookMaxS (SET_HEAD; the tree's own
// looks come in between and are as good).
void Alive::sit_look(double now) {
  if (now < look_at_) return;
  double pan = rng_.uniform(-kSitLookPanDeg, kSitLookPanDeg);
  double tilt = rng_.uniform(kSitLookTiltLo, kSitLookTiltHi);
  if (rng_.random() < 0.25) pan = 0;  // back to straight ahead now and then
  look_at_ = now + rng_.uniform(kLookMinS, kLookMaxS);
  if (client_look(link_, pan, tilt)) {
    looked_ = true;
    looks_++;
  }
}

// A small move's trick to the player; the next after it and a pause.
bool Alive::play_move(const tricks::Trick& t, AliveMove m, double now, bool standing) {
  const char* why = nullptr;
  const char* problem = tricks::trick_problem(t);
  play_ = problem == nullptr ? player_.start(t, false, tricks::kSpeedUnity, &why) : 0;
  uint32_t ticks = 0;
  tricks::total_ticks(t, tricks::kSpeedUnity, &ticks);
  double pause = standing ? rng_.uniform(kStandPauseMinS, kStandPauseMaxS)
                 : rng_.random() < kSitRestChance ? rng_.uniform(kSitRestMinS, kSitRestMaxS)
                                                  : rng_.uniform(kSitPauseMinS, kSitPauseMaxS);
  next_at_ = now + ticks * kTickS + pause;
  last_ = m;
  if (play_ == 0) {
    sit_failures_++;
    logf(log_, LogLevel::Warn, "alive: %s (%s) not played: %s", alive_move_name(m), standing ? "standing" : "sitting",
         problem != nullptr ? problem : why != nullptr ? why : "?");
    return false;
  }
  moves_++;
  counts_[(int)m]++;
  if (standing)
    logf(log_.status(), LogLevel::Info,
         "alive: %s (standing, %u frames, %u ticks; the body pitch %d roll %d lower %d forward %d, tenths)",
         alive_move_name(m), (unsigned)t.n_frames, (unsigned)ticks, d_iround(stand_pose_.pitch * 10),
         d_iround(stand_pose_.roll * 10), d_iround(-stand_pose_.dh * 10), d_iround(stand_pose_.xs * 10));
  else
    logf(log_.status(), LogLevel::Info, "alive: %s (sitting, %u frames, %u ticks)", alive_move_name(m),
         (unsigned)t.n_frames, (unsigned)ticks);
  return true;
}

void Alive::poll(double now, Mode mode, bool moving, bool calm, double head_pan, double head_tilt, uint8_t where) {
  head_pan_ = head_pan;
  head_tilt_ = head_tilt;
  // the engine's stretch: the one asked for made a slice a pass; else the personality's made ahead of time
  if (stretch_.state() == engine::PlanState::Planning) stretch_.plan(model_, engine::slice_left());
  else if (has_stretch_) stretch_.warm(model_, stretch_goal(true), engine::slice_left());
  // the original's tricks: the one drawn made a slice a pass; else every one screened by the model, ahead
  if (skills_.state() == engine::PlanState::Planning) skills_.plan(model_, engine::slice_left());
  else skills_.screen_all(model_, engine::slice_left());
  if (mode != mode_) {  // another mode: what plays of ours stops, the layer starts again
    if (variant_ != Variant::None) leave();
    mode_ = mode;
  }
  if (mode == Mode::Off) {  // the runner stopped (or a laptop client holds the body), nor idle standing
    drop_asked("the random mode stopped");
    trick_at_ = 0;
    making_k_ = -1;
    return;
  }
  bool random = mode == Mode::Random;
  if (!random) {
    drop_asked("the random mode stopped");
    calm = true;
  }
  if (pending_ && now - pending_at_ > kTrickWaitS && (variant_ == Variant::None || !calm || moving)) {
    char why[48];
    format(why, sizeof why, "not sitting or standing in %d s", (int)kTrickWaitS);
    drop_asked(why);
  }
  if (moving || !calm) {  // a posture move or a walk under way, or the tree naps, greets, startles: wait
    if (variant_ != Variant::None) leave();
    return;
  }
  Variant v = wanted();
  if (!random && v == Variant::Sit) v = Variant::None;  // idle: standing only
  if (v != variant_) {
    if (variant_ != Variant::None) leave();
    if (v == Variant::None) return;
    enter(v, now);
  }
  const BodyState& b = link_.state();
  bool idle = b.has_telemetry && b.telemetry.mode == KILO_MODE_IDLE;
  if (variant_ == Variant::Stand) {
    if (player_.busy() || !idle) return;
    if (!ready(where, KILO_POSTURE_STAND)) return;
    if (random && ((pending_ && now >= entered_ + kAskedSettleS) || now >= next_at_) && trick_due(now) &&
        play_trick(now))
      return;
    if (making_k_ >= 0) return;  // the stretch is being made: nothing else meanwhile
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
  if (player_.busy() || !idle) return;
  if (!ready(where, KILO_POSTURE_SIT)) return;
  if (((pending_ && now >= entered_ + kAskedSettleS) || now >= next_at_) && trick_due(now) && play_trick(now)) return;
  if (making_k_ >= 0) return;  // the stretch is being made: nothing else meanwhile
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
