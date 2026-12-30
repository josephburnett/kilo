// kilo: what Kilo is and what he is now, in one structure. The mind keeps one (Mind::kilo()); every part
// that asks about him reads it, and nothing keeps its own copy of a field here.
//
//   Body  what he is: the one body model (planner/model.h BodyModel: geometry, masses, servo response and
//         limits, travel, the board's balance and fall reflex, the corrections for this robot; built from
//         the model's numbers: the live ones on Kilo, the frozen ones in the unit tests, others in a replay) and the pack's
//         marks (spec [battery], in mV); and the model's numbers as such (proto/kilo_model.h Numbers), which
//         the stages read (protocol/streams.toml). The mind builds one; every planner, the predictor, the watch, the
//         walker, the guard and the balance judge are given it (as the BodyModel it is) and read no model
//         constant of their own.
//   Now   what he is now, each part filled in one place and recorded as a typed record whenever it changes
//         (spec now_*):
//           battery   power/battery.h Battery: the last reading, the pack at rest, the level judged against
//                     the marks, the tired latch, made by the stage battery_now;
//           pack_expected, pack_residual  power/draw.h: what the pack should read now with what draws on it, and how far
//                     off it is, made by the stages pack_expect and pack_residual;
//           reading   state/reading.h Reading: the last TELEMETRY, when it came and which one it is;
//           sensed    state/sensed.h Sensed: what he is, made of the readings by the stage state_estimate: how
//                     still and since when, how far off what is ahead of him is, the posture he is in, down;
//           asked     state/asked.h Asking: the posture asked of him, and by whom;
//           owner     state/owner.h Owner: who has the body (a trick, a walk, a posture move, the get-up,
//                     the self-measurement, the laptop, ...), made by the stage arbiter of what the request
//                     path tells it (TURN), read by every gate; recorded as ACTIVITY;
//                     How he is at one moment, to start a move from, is state/moment.h Moment, made of these:
//                     moment_now();
//           sent      state/pose.h Sent: the last POSE key sent, and where the last keys and SET_HEADs have
//                     the head and his way ahead: the joints or feet commanded, the attitude the
//                     model expects there, what the model has him stand on (no record of its own: it is a
//                     recorded frame);
//           camera    camera/camera.h State: whether there is a camera, what it sends, whether frames
//                     arrive, or why not;
//           want      state/want.h Want: the wish, what a key or the laptop asked him to end up doing, on
//                     its way there (the newest key wins), recorded on every change.
//   Around  what is around him now (state/around.h): where he is in the world, the landmarks and the floor, kept
//         by the estimator on a core of its own. Kilo has where the newest whole one lies.
#ifndef KILO_MIND_STATE_KILO_H
#define KILO_MIND_STATE_KILO_H
#include "camera/camera.h"
#include "planner/model.h"
#include "power/battery.h"
#include "power/draw.h"
#include "proto/kilo_model.h"
#include "state/around.h"
#include "state/asked.h"
#include "state/lying.h"
#include "state/moment.h"
#include "state/owner.h"
#include "state/pose.h"
#include "state/reading.h"
#include "state/sensed.h"
#include "state/want.h"

namespace kilo {
namespace state {

struct Body : planner::BodyModel {
  ModelNumbers numbers;
  power::BatteryMarks battery;
  // moves: what each named move needs of the pack (MindConfig::battery_moves). n: the model's numbers, others
  // than the source's to run the stages over a recording with them.
  explicit Body(const power::MoveTable& moves, const ModelNumbers& n = kSpec)
      : BodyModel(n), numbers(n), battery(power::battery_marks(n, moves)) {}
  Body(const Body&) = delete;  // one body: everything holds a reference to it
  Body& operator=(const Body&) = delete;
};

// Whether sight is in use, and by what (flags sight_use): the one switch for the pictures a person could look at. The
// working picture and the whole frame are recorded only while it is on; what sight makes of them (REDUCED, TRACKS, where he
// is) is recorded whenever he is awake and not in maintenance. It is asked for through the request path (request.h: a
// sight session, or a mode that looks about) and goes off by itself when he goes limp, falls asleep or is put into
// maintenance. SIGHT_USE says each change.
// failed: whose core has stopped for the rest of the boot (flags sight_part; CORE_FAULT says what it was). It costs him his sight, or
// his place in the map, and nothing else: no key and no protection waits for either.
struct Sight {
  uint8_t by = 0;
  uint8_t failed = 0;
  bool in_use() const { return by != 0; }
};

struct Now {
  Sight sight;
  power::Battery battery;
  power::PackExpected pack_expected;
  power::PackResidual pack_residual;
  Reading reading;
  Sensed sensed;
  Asking asked;
  Sent sent;
  OffFeet off_feet;
  camera::State camera;
  Want want;
  Owner owner;
  bool lay = false;  // whether he lay when the board was last heard (Mind::poll, once a pass): lying()'s word once it is silent
  explicit Now(const Body& b) : battery(b.numbers, b.battery), sensed(b, b.numbers) {}
};

// Kilo's posture as it is recorded (spec now_posture): what he is and what was asked, in one.
kilo_now_posture_t posture_now(const Now& now);
// Whether the one says something else than the other; what changes only with the state goes with it.
bool differs(const kilo_now_posture_t& a, const kilo_now_posture_t& b);

// Kilo now, as a move starts from him: the joints the posture asked of him gives (what he was given last; STANCE: STAND's
// legs), but the head's where it is (sent: state/pose.h, the one place that has it; null: not known), what he stands on
// in it, and the attitude he reads. False: nothing says where his joints are (a walk or a
// trick has them, he fell, he is limp). With a motion sensor that has failed the attitude is the posture's own.
bool moment_now(const Asked& asked, const Reading& reading, const Sent* sent, Moment* out);
// The posture he is in (enum posture STAND, SIT, REST): as the estimate has him; while it cannot tell (he moves), the
// one he was last asked into, and standing while he walks or nothing was asked. 0: another one (the calibration's).
uint8_t posture_at(const Now& now);

struct Kilo {
  Body body;
  Now now;
  const Around* around = &kNothingAround;  // the newest, never null; it stays as it is until the mind's next pass
  // n: the model's numbers, others than the source's (null: the source's).
  explicit Kilo(const power::MoveTable& moves, const ModelNumbers* n = nullptr) : body(moves, n != nullptr ? *n : kSpec), now(body) {}
  Kilo(const Kilo&) = delete;  // Now refers to Body
  Kilo& operator=(const Kilo&) = delete;
  // How he lies (state/lying.h). heard: the board is.
  Lying lying(uint64_t now_us, bool heard) const;
  // Lying in REST with the servos powered and nothing moving him, for light sleep's idle count (power/sleep.h): the board holds a pose
  // it does not balance in (sensed.board_rest), and REST the goal asked. With no goal (after a mind restart the
  // board kept the REST its watchdog took, or the last one asked) TELEMETRY alone must say it; that is also the
  // pose held after a warm reboot and the calibration postures, so then the range (echo(): every echo's median)
  // must also have had the floor under his nose, from [loops.posture] floor_min_mm to floor_max_mm, within
  // floor_fresh_ms of now_us (a missed echo does not count against it).
  bool rest_held(uint64_t now_us) const;
};

}  // namespace state
}  // namespace kilo

#endif
