// alive: small, slow moves so Kilo reads as alive: the head, the tail and
// small shifts of his weight, nothing that moves him from his place.
//
// Two modes (poll()):
// - Random: the behaviour runner runs (the remote's A5). The layer runs next
//   to the runner, outside its tree; the tree holds the head between moves (its looks, SET_HEAD), the layer the legs
//   and the tail, and the head while a standing move plays. Sitting and standing moves, and now and then one of the
//   tricks (below).
// - Standing: the runner is off and he has stood idle a while (the Mind:
//   nothing asked of him for [loops.alive] idle_stand_s, standing, no laptop holding the
//   body, not measuring, the guard only watching, awake).
//   Standing moves only, the head's looks among them; no tricks, no sitting.
//
// Every move is a short trick of the movement engine played by the trick
// player like any other (predicted on the one body model, every POSE carrying
// the model's attitude, watched, OFF BALANCE stops it, logged): sitting
// "alive_sit", standing "alive_stand". The next waits for it to end, a pause,
// and for the state estimate to have him settled in the posture
// (intent/estimate.h: SITTING, STANDING), or for the move before to be one of
// ours that ended where it began. Why: a sitting move started while
// the guard's back-off still has him standing (SIT latched, the walk back not
// yet streaming) is 28 degrees off the model. Which of the two the layer is in
// is the posture held: the one latched, or the end posture of the play that
// ended; when neither (a play refused after one that ended and cleared its
// goal), where the state estimate has him settled, as a key's trick is made
// from; settled in neither, the layer does nothing. Held or pushed off the
// posture (state/sensed.h as_held) it starts nothing by itself; a trick asked for plays.
//
// Standing (STAND latched): each move is up to five keyframes off STAND and
// back to it (plan_stand): mostly the head (a look
// turned and tilted and held, a quick glance, a slow scan side to side, the
// head cocked up or down) and the tail (a swish, a slow wave, two quick
// twitches, laid to one side and held), often both, at once or one after the
// other; the body's moves (a weight shift, a lean, a crouch, a shoulder dip, a
// sway, a stretch) about one in six, small, and each with a
// look. Every frame carries the head and the tail (in both modes: the head
// starts and ends where a SET_HEAD hold has it). The legs of every frame come from the body's pose over
// the feet where STAND has them (stand_legs: the body shifted fore or aft,
// pitched, rolled, lowered, every foot on the flat floor), so no foot leaves
// the floor or slides and his place and heading do not change (the feet stay
// where they were within a millimetre: kernel/host/tests/test_guard.cpp).
// Each pose keeps the centre of mass stand_margin_mm inside the four feet (the
// model's stability) and no leg servo carries more than [alive]
// stand_load_kgcm; a pose past either is scaled down until it fits. The looks
// stay above stand_look_tilt_lo_deg: the beam then meets the floor beyond the still
// guard's BLUE (guard.h), and the guard takes the look's tilt from the trick
// (state/pose.h).
//
// Sitting (SIT latched): each move is a short trick off SIT (kSitMoves): a
// lean to one side (the front knees and shoulders against each other), the
// shoulders forward or back, one shoulder dipping, a sway, a stretch of the
// front legs, the hips lowering, a tail swish, a front paw lifted (the weight
// on the other side first), a shrug. Lively: 4-14
// degrees (the tail 15-30), quick frames, and mostly short pauses (0.3-2 s,
// one in five a rest of 3-5 s). Between and during them the head looks around
// (SET_HEAD, a new look every 0.8-3 s, 45 degrees to each side). Every move
// inside what the joints reach and statically stable on Kilo
// (mind/tests/test_alive_sit.py). flinch(): the distance guard's "very close
// while sitting": shoulders and knees back, the head pulled up, the tail up,
// held 0.9 s, back to SIT.
//
// The tricks (Random mode only): now and then, sitting or standing, one of all the tricks he has (engine/maker.h
// trick_name) instead of a small move, made by the mind's one maker (this layer asks last of all who ask) from the pose
// he holds and back to it: drawn by weight (pick_trick()), those on no key and those played least before the others, and
// whatever the check expects of it: a play is how that is found out. One that begins standing only comes while he
// stands. The engine's own moves at alive.trick_speed x their pace (the stretch made ahead at it), the original's at
// theirs; the wait between two is drawn from 0.5 to 1.5 x alive.trick_every_s (in the exploring mode [loops.explore] trick_every_s), and the same trick never
// comes twice in a row. A trick the maker refuses (its battery, as every
// named move's: Requests::battery_allows) is not played: a TRICK_CHOICE record, no signal (one a
// key asked for: below), and the next is drawn after the same wait. The small moves are not judged for
// the battery. request_trick() (the remote's A5 while the runner
// runs) asks for one, every press: when nothing plays, it plays at the next pass; while
// a small move or a trick plays, or while he gets up for the one asked
// before, it is the next, played as soon as that ends. One trick under way
// and one next: a press beyond that is refused. Each is drawn unlike the one
// before it. Napping, greeting or startled (the tree's choice not calm), the
// mind pauses the tree and sits him up (or keeps him standing) for it:
// trick_asked() (Mind::alive_wake); a posture move under way (moving) is
// waited for. Not sitting or standing in trick_wait_s, the asked tricks are
// dropped. A trick a key asked for that does not play (the maker refuses it:
// its battery, no way made, the planner busy for another asker; the
// player refuses it; the wait for sitting or standing runs out) is the key's
// refusal: asked_refused() hands it to the remote once (remote.h
// BehaviourHook::trick_refused), which counts it as the key's and the Mind
// shows the key's refused signal (orange for the battery). The ones it draws
// itself stay silent, and so do the asked ones dropped because the random mode
// ended (a key, the laptop, the wind-down: what ended it is the person's act or
// says so itself). The tricks count as tricks for the rest of the mind
// (Mind::trick_playing: quiet, the distance guard waits for its end); the
// small moves do not (the guard watches him as sitting or standing).
//
// Timing and choice come from a seeded RNG (the runner's seed): a pause of
// stand_pause_min_s to stand_pause_max_s between standing moves, never the same move twice in
// a row, the sizes and sides drawn each time; the tricks' choice and timing
// from a second one. All of it stops at once with stop() (the runner stopped,
// a key, the laptop, the guard acting): a move under way stops back to its
// posture (the player's stop).
#ifndef KILO_MIND_BEHAVIOUR_ALIVE_H
#define KILO_MIND_BEHAVIOUR_ALIVE_H
#include <stdint.h>
#include "behaviour/personality.h"
#include "engine/make.h"
#include "engine/predict.h"
#include "link/serial_link.h"
#include "planner/model.h"
#include "platform.h"
#include "record/events.h"
#include "request/request.h"
#include "state/asked.h"
#include "state/kilo.h"
#include "util/logring.h"
#include "util/seeded_random.h"

namespace kilo {
namespace behaviour {

using AliveNumbers = ModelNumbers::Loops::Alive;  // spec [loops.alive], which says what each is
inline double draw_from(SeededRandom& dice, const double (&r)[2]) { return dice.uniform(r[0], r[1]); }

// The body's pose over STAND's feet: degrees (pitch nose down +, roll right side up +, as TELEMETRY) and mm
// (lower -, forward +).
struct BodyPose {
  double pitch, roll, dh, xs;
};
// The feet where STAND has them, the body in pose p over them (planner::leg_lengths: every foot on the flat
// floor), as the legs' joint angles (canonical joints 3..10, degrees; the paw wash's IK) into ang; false when
// a foot is out of reach. p all 0 gives STAND's own angles.
bool stand_legs(const planner::BodyModel& m, const BodyPose& p, double ang[KILO_JOINT_COUNT]);

enum class AliveMove : uint8_t {
  Shift, Lean, Height, Dip, Sway, Look, Stretch, Hips, Tail, Paw, Shrug, Flinch,
  Glance, Scan, Cock, Wave, Twitch, TailSide, kCount
};
// The standing moves' kinds (plan_stand): the head's, the tail's, the body's (rare and small).
bool head_move(AliveMove m);
bool tail_move(AliveMove m);
const char* alive_move_name(AliveMove m);
// Each move's weight in the draw of the next one (AliveMove's order).
const double* alive_weights(const AliveNumbers& n, bool standing);

// A sitting move (alive.cpp kSitMoves): per keyframe, each joint's change from SIT in percent of
// the amplitude (canonical order); sided: mirrored half the time.
struct SitMoveDef {
  AliveMove move;
  const char* name;
  double (ModelNumbers::Loops::IdleSit::*size)[2];  // the amplitude, degrees: drawn from the first to the second
  bool sided;
  uint8_t n;  // keyframes before the one back to SIT
  struct {
    int8_t c[KILO_JOINT_COUNT];
  } f[3];
};
const SitMoveDef* sit_move_def(AliveMove m);

// The small moves' maker (the stage move_make, engine/make.h): the move by its name, from STAND or SIT, its sizes and
// times drawn from the dice it is given. A standing move starts and ends with the head where the start has it.
class SmallMaker final : public engine::Making {
 public:
  static constexpr int kMaxSteps = 6;  // keyframes in one move, the one back included
  SmallMaker();
  const tricks::Trick& standing() const { return stand_; }
  const tricks::Trick& sitting() const { return sit_; }
  const BodyPose& pose() const { return stand_pose_; }    // the last standing move's largest
  const SeededRandom& dice() const { return rng_; }       // after it

 private:
  engine::PlanState begin(const state::Body& m, const engine::MakeAsk& a) override;
  void plan_stand(const state::Body& model, AliveMove m, double scale, double head_pan, double head_tilt);
  void plan_sit(const state::Body& model, AliveMove m, double scale);
  void build_sit(const state::Body& model, const SitMoveDef& d, double a, bool mirror, bool head);

  SeededRandom rng_;
  tricks::Keyframe sit_frames_[kMaxSteps] = {}, stand_frames_[kMaxSteps] = {};
  tricks::Trick sit_ = {}, stand_ = {};
  BodyPose stand_pose_ = {0, 0, 0, 0};
};

class Alive {
 public:
  enum class Mode : uint8_t { Off, Random, Standing };

  // Its moves and tricks are asked of the request path (request/request.h) as the Idle layer's.
  Alive(SerialLink& link, request::Requests& requests, LogRing& log, uint64_t seed,
        const Personality& personality = kPersonality);
  void set_events(record::EventLog* events) { events_ = events; }

  // Every pass. mode: Random (the runner on, no laptop client holding the body), Standing (the Mind's idle
  // standing), Off; moving: a posture move (an intent), a walk or a key's action has the body, the layer
  // waits; calm: the tree's choice is idle or explore, or the mind got him up for an asked trick (Random
  // only); head_pan, head_tilt: where a SET_HEAD hold has the head (0 when not held: a standing move starts
  // and ends there); hold: nothing new begins (an act of the exploring mode is under way or due), and what plays is
  // left to play to its end; asked: what was asked (Kilo::now.asked: the goal latched, else the end
  // posture of the trick that ended; state::kNoPosture none); where: the posture the state estimate has him
  // settled in and his attitude against the posture's (Kilo::now.sensed). now in seconds.
  void poll(double now, Mode mode, bool moving, bool hold, bool calm, double head_pan, double head_tilt, uint8_t asked,
            const state::Sensed& sensed);
  // The setting of the behaviour (tree.h Context::exploring): exploring, the tricks come at the exploring mode's rate.
  // floor: there is floor he knows about his feet for a trick (map/footing.h): exploring, a trick of his own waits for it.
  void set_exploring(bool on, bool floor) {
    if (on != exploring_) trick_at_ = 0;  // (the wait for the next is drawn anew)
    exploring_ = on, floor_ = floor;
  }
  // At once: a move under way or a trick stopped (back to its posture), the sitting looks' head straight.
  void stop();
  // The guard's lean back while sitting (a trick on the legs, the head and the tail); false if the
  // player is busy or refused it.
  bool flinch(request::Asker who);
  // A5 while the runner runs: one of the tricks, now or after what plays (see above). *what: the
  // remote's log line. False: refused (one under way and one next already).
  bool request_trick(double now, const char** what);
  // The trick a key asked for that did not play, once: the remote's line ("random mode: hi asked for refused:
  // ..."), *reason (enum key_reason) the maker's or the request path's; null when none is owed.
  const char* asked_refused(uint8_t* reason);
  // An asked trick waits to start (the next, or one he is got up for).
  bool trick_waiting() const { return pending_; }
  // Asked tricks still owed: one waiting, one after it, or the asked one playing.
  bool trick_asked() const { return pending_ || queued_ || (asked_playing_ && trick_playing()); }
  // One of the tricks plays (the player busy with it).
  bool trick_playing() const;
  // One of the small moves plays (sitting, standing or the flinch).
  bool move_playing() const { return owner_.small_move(); }
  // The posture the small move that plays is made from and comes back to (SITTING, the flinch too, or STANDING);
  // UNKNOWN: none plays.
  intent::State moves_from() const;
  // Something close: a standing small move back to standing over a few ticks, once.
  void give_way();
  // The last trick started (its name, "" before the first), how many, how many failed.
  const char* last_trick() const { return lib_name_; }
  uint32_t tricks_played() const { return tricks_; }
  uint32_t trick_failures() const { return trick_failures_; }
  double next_trick_at() const { return trick_at_; }  // the next occasional one (0: not timed yet)
  uint32_t looks() const { return looks_; }

  // The posture the layer moves from (intent/table.h State: STANDING, SITTING, else UNKNOWN).
  bool standing() const { return held_ == intent::State::Standing; }
  bool sitting() const { return held_ == intent::State::Sitting; }
  Mode mode() const { return mode_; }
  uint32_t moves() const { return moves_; }
  uint32_t moves_of(AliveMove m) const { return counts_[(int)m]; }
  AliveMove last_move() const { return last_; }
  void metrics_line(char* out, uint32_t n) const;
  // The next trick drawn, one of engine::trick_name's, from this posture: never `avoid`.
  int pick_trick(int avoid, uint8_t from);
  // For the tests: plan one move as poll() would, nothing sent (the pose drawn into *pose when not null);
  // scale: the body's share (and a sitting move's amplitude) as poll() scales it down after the model said
  // the drawn one tips him (1: as drawn).
  const tricks::Trick& plan_stand_move(AliveMove m, BodyPose* pose = nullptr, double scale = 1.0) {
    make_small(m, true, scale);
    if (pose != nullptr) *pose = small_.pose();
    return small_.standing();
  }
  const tricks::Trick& plan_sit_move(AliveMove m, double scale = 1.0) {
    make_small(m, false, scale);
    return small_.sitting();
  }
  // The moves the model said tip him, drawn again smaller before any was played (never a refusal).
  uint32_t redraws() const { return redraws_; }

 private:
  // the posture the layer moves from: what was asked, else the estimate's
  intent::State wanted(uint8_t asked, uint8_t where) const;
  void enter(intent::State v, double now);
  void leave();
  AliveMove pick(bool standing);
  engine::PlanState make_small(AliveMove m, bool standing, double scale, request::Asker who = request::Asker::Idle);
  // the drawn move checked on the one predictor first (as the player will): drawn smaller while it tips
  void draw(AliveMove m, bool standing, double now);
  void check_drawn(double now);
  void sit_look(double now);
  const char* ask_play(request::Asker who);
  bool play_move(AliveMove m, double now, bool standing);
  bool ready(uint8_t where, uint8_t posture) const;
  uint8_t posture_for_trick() const;  // enum posture: the one a trick now begins in
  void drop_asked(const char* why, bool refused);
  void refuse_asked(const char* name, const char* why, uint8_t reason);
  bool play_trick(double now);
  double trick_speed() const;
  double trick_every() const { return exploring_ ? pers_.exploring_trick_every_s : pers_.alive_trick_every_s; }
  bool trick_due(double now) const;

  SerialLink& link_;
  record::EventLog* events_ = nullptr;
  void chose(uint8_t event, bool asked, int k, const char* why = "");  // enum trick_choice
  request::Requests& req_;
  const state::Owner& owner_;  // who has the body
  const tricks::TrickPlayer& player_;
  engine::Maker& maker_;  // makes the tricks, asked through req_ as for every other asker
  LogRing& log_;
  SeededRandom rng_;
  const AliveNumbers& n_;  // this layer's numbers, of Kilo's body (state/kilo.h Body)
  intent::State held_ = intent::State::Unknown;
  Mode mode_ = Mode::Off;
  double entered_ = 0, next_at_ = 0;
  AliveMove last_ = AliveMove::kCount;
  SmallMaker small_;  // the small move drawn last
  uint32_t play_ = 0;
  engine::Foresee foresee_;
  engine::Predictor pred_;          // the small move drawn, predicted before it is played
  bool drawn_ = false;              // ... one is being predicted
  bool drawn_standing_ = false;
  AliveMove drawn_move_ = AliveMove::kCount;
  double drawn_scale_ = 1.0;
  uint32_t redraws_ = 0;
  double head_pan_ = 0, head_tilt_ = 0;  // where a SET_HEAD hold has the head (the standing moves start there)
  uint32_t moves_ = 0, counts_[(int)AliveMove::kCount] = {}, sit_failures_ = 0, looks_ = 0;
  double look_at_ = 0;
  bool looked_ = false;  // the sitting looks moved the head
  // the tricks
  const Personality& pers_;
  SeededRandom trick_rng_;
  uint32_t ticket_ = 0;                 // the maker's, for the trick being made
  int making_k_ = -1;                   // the trick due while it is being made
  const tricks::Trick* lib_ = nullptr;  // the last one started
  const char* lib_name_ = "";
  uint32_t lib_play_ = 0;
  uint16_t drawn_plays_[engine::kTricks] = {};  // of each trick, played by this layer since the start
  int last_trick_ = -1, pending_k_ = -1, queued_k_ = -1;
  bool pending_ = false, queued_ = false, asked_playing_ = false;
  bool exploring_ = false, floor_ = true;
  double trick_at_ = 0, pending_at_ = 0;
  uint32_t tricks_ = 0, trick_failures_ = 0;
  char what_[96] = {};
  char refused_[160] = {};  // an asked trick's refusal, owed to the remote (asked_refused())
  uint8_t refused_reason_ = KILO_KEY_REASON_NONE;  // enum key_reason
  bool refusal_owed_ = false;
};

}  // namespace behaviour
}  // namespace kilo

#endif
