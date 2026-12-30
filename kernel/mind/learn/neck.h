// neck: the neck as his pictures show it, measured from a recording: the numbers of [model.head] that say where the two
// servos have the head (state/view.h head_in_body, the one place that has the neck). The laptop's only.
//
// What it reads: the stretches in which his body is still and his head is told to move. Between two pictures one after the
// other the picture turns by so much to the right, down and clockwise (NeckPair::seen): by the points both pictures have
// (TRACKS), where the recording has them, else by the picture's own motion (MOTION). The model says what that turn should
// be, from what the head was told at the two moments and what the gyro says of the body between them (cross/turn.h
// picture_turn). The neck that leaves least of the difference over all the pairs is the answer; its spread is over the
// stretches drawn again.
//
// What the pictures can tell apart, and what not:
//   tip, lean    the axis the pan turns about: a pan about a tipped axis rolls the picture, and the roll needs no lens
//   pan, tilt    the share of what it is told each servo turns. A pan at two tilts tells the tilt's share without the lens
//                (the roll and the shift change with the tilt as the sine and the cosine of the tip less the tilt), and the roll's size
//                the pan's. With an upright neck or pans at one tilt only, a servo's share and the lens come as a product
//   lens         what a degree of turn is in the picture against [model.camera] focal: the shift's size, once the shares are known
//   late         (from every pair, not from the steady ones alone) how much later than the model has it the head is where it was told: the head's two servos against the
//                model's ([model] servo_lag_ms and servo_tau_ms, which are his legs' under load), together with the camera's
//                own delay ([sources.camera] lag_ms, which learn/lag.h measures): the pictures alone do not say which
// Not told: where the head's two zeros are (a camera pitched in the head reads as a tip of the axis, one turned aside as
// nothing a still body shows), and where the lens sits off the axes: that shows as near things moving against far ones,
// by a share of how far they are, which no picture says. The fit takes every turn of the picture for a turn of the camera
// alone, so near things make it wrong by that share: it is in each number's spread (NeckFit::off_axis), and the sweep is to
// be made with nothing near.
//
// The numbers are [loops.neck]'s.
#ifndef KILO_MIND_LEARN_NECK_H
#define KILO_MIND_LEARN_NECK_H
#include <vector>
#include "learn/stats.h"
#include "record/reader.h"
#include "state/kilo.h"
#include "state/view.h"

namespace kilo {
namespace learn {

struct Neck {
  static constexpr int kNumbers = 6;
  double tip = 0, lean = 0;   // deg: the pan's axis, its top forward and to his left ([model.head] pan_tip_deg, pan_lean_deg)
  double pan = 1, tilt = 1;   // the share of what it is told each servo turns (pan_scale, tilt_scale)
  double lens = 1;            // the lens's length over [model.camera] focal
  double late_ms = 0;         // the head is where it was told this much later than the model has it (cross/checks.h head_turned)
  double& operator[](int i) { return i == 0 ? tip : i == 1 ? lean : i == 2 ? pan : i == 3 ? tilt : i == 4 ? lens : late_ms; }
  double operator[](int i) const { return const_cast<Neck&>(*this)[i]; }
  // The model's own: its neck, its lens, no later.
  static Neck of(const ModelNumbers& n);
  // Those numbers with this neck in place of theirs.
  ModelNumbers in(ModelNumbers n) const;
};

// Two pictures, one after the other, and how the picture turned between them.
struct NeckPair {
  double from_us = 0, to_us = 0;  // their stamps (FRAME)
  double seen[3] = {0, 0, 0};     // deg: to the right, down, clockwise; the first two by the model's lens
  double body[3] = {0, 0, 0};     // deg: how the gyro has the body turn between them: pitch, roll, yaw
  int stretch = 0;                // which run of pairs it is of: one further than a second from the one before begins a new one, and so
                                  // does the one after [loops.neck] stretch_pairs
};
// What the board put out for the head at a reading (state/pose.h Sent): what its servos were told then.
struct NeckWay {
  double at_us, pan, tilt;
  bool held;  // the board drove both, and no stream of keys had his legs
};

struct NeckSeen {
  bool by_points = false;         // from the points two pictures share; false: from each picture's own motion
  bool steady = false;            // only the pairs about which the head was told to turn steadily
  std::vector<NeckPair> pairs;    // in which his body was still and the head was told to turn
  std::vector<NeckWay> ways;      // every reading's
  int stretches = 0;
  double pan_deg = 0, tilt_deg = 0;  // how far apart the pan and the tilt were told over them
  double far_mm = NAN;            // how far off what he looked at was: the middle of the distance sensor's readings about the
                                  // pairs; with none, as far as it hears (nothing nearer answered)
};

struct NeckFit {
  bool any = false;               // false: too few pairs, or the pan was told over too little
  bool told[Neck::kNumbers] = {};  // which of the numbers the pairs tell; the others are the model's
  Neck is, sd;                    // sd NAN: not told, or fewer than three stretches. In it: the spread over the stretches drawn
                                  // again, and what the lens's place off the neck's axes may add (off_axis)
  // The lens sits off the axes ([model.camera] place_mm), so a turn of the head also moves it, and near things move in the
  // picture by more than the turn: by this share of it at most, the lens's distance from the neck over how far off things
  // were. The fit has no distances and takes every turn for a turn alone.
  double off_axis = 0;
  int rounds = 0;
  double moved_deg = 0;           // rms of the pictures' turn, a pair
  double left_deg = 0;            // ... of what the fitted neck leaves of it
  double left_plain_deg = 0;      // ... and a neck upright, its servos turning all they are told, the model's lens, no later
  // The two numbers the pairs tie most to each other (how one moves when the other is moved, -1 to 1): what they tell
  // as a sum or a product more than each by itself.
  int tied[2] = {0, 0};
  double tied_by = 0;
};

// What the recording shows. motions_only: as if it had no points. steady_only: only the pairs about which the head was told
// to turn steadily: the servos are then behind what they are told by a time and nothing else, which is all the model has of
// them (cross/checks.h head_turned). Where a move begins and ends they follow in their own way, and pairs from there alone
// (the points of a fast move: its middle smears) give a wrong share.
NeckSeen neck_seen(const recording::Recording& r, const state::Body& body, bool motions_only = false, bool steady_only = false);
// hold_lens: the lens is the model's, and each servo's share is what shows of it by that lens.
NeckFit neck_fit(const state::Body& body, const NeckSeen& seen, bool hold_lens = false);
// What the model with a neck says of each pair: what the head was told at its two pictures, and the picture's turn (as seen
// is: deg, the first two by the model's lens). NAN: the keys do not reach.
struct NeckSaid {
  state::Head from, to;
  double turn[3];
};
std::vector<NeckSaid> neck_says(const state::Body& body, const NeckSeen& seen, const Neck& neck);
// What a neck leaves of the pairs: seen less what the model with that neck says, rms deg a pair; NAN: none can be said.
double neck_leaves(const state::Body& body, const NeckSeen& seen, const Neck& neck);

}  // namespace learn
}  // namespace kilo

#endif
