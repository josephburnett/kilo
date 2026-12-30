// gathered: what the laptop's measurements of his sources against each other (learn/lag.h, learn/neck.h) take from a recording, read
// once and in one way: the gyro's samples on the mind's clock, where the keys had the head at each reading, the attitudes,
// the distance readings, the pictures' times and how each moved.
#ifndef KILO_MIND_LEARN_GATHERED_H
#define KILO_MIND_LEARN_GATHERED_H
#include <algorithm>
#include <array>
#include <vector>
#include "cross/checks.h"
#include "engine/posture.h"
#include "learn/lag.h"
#include "perception/approach.h"
#include "proto/kilo_streams.h"

namespace kilo {
namespace learn {

// Where the keys had the head and his way ahead, as late as the servos follow them, at a reading.
struct Way {
  int64_t at_us;
  double pan, tilt, ahead;
  bool held = true;  // the board drove the pan and the tilt, and from where is known (state/pose.h Sent::Own given)
  bool stream = false;  // a stream of keys had his legs
};
struct Attitude {
  int64_t at_us;
  double pitch, roll;
  bool stream;
};
// A new reading of the distance sensor, whatever it read (0: no echo), with what says where its beam went: where the keys
// had the head (as late as the servos follow), the attitude, and how high his body's origin then was (cross/checks.h
// height_at: by his legs' keys in a stream, else as he stands).
struct Sounded {
  int64_t at_us;
  double mm, pan, tilt, pitch, roll, height;
  bool held, stream;   // as Way's
};
// What the board put out for his legs (JOINTS, once a second): how far the furthest of them was from the standing posture's, degrees.
struct Legs {
  int64_t at_us;
  double off_stand;    // INFINITY: a leg was limp
};

// A way's number at a moment, between the two readings about it; NAN: before the first or after the last.
double between(const std::vector<Way>& w, double us, double Way::*v);

struct Gathered {
  const state::Body& body;
  const Values ls;
  std::vector<cross::Sample> samples;
  std::vector<Way> ways;
  std::vector<Attitude> attitudes;
  perception::Range range{body.numbers};  // (its judgement of what is a reading; its median would add a lag of its own)
  std::vector<Way> ranges;  // (ahead: the reading, mm; pan, tilt: where the beam was, his own turn with the head's)
  std::vector<Sounded> sounded;  // every new reading of the sensor, the floor's and no echo too (learn/floor.h)
  std::vector<Legs> legs;
  std::vector<kilo_rec_motion_t> motions;
  std::vector<std::pair<uint32_t, int64_t>> frames;
  Values pack_counts;
  Values board_s, mind_s, late_ms;  // the board's clock and the mind's at each reading since the board last started, and how late it was read
  Pair joints{"joints", "board", "the keys sent (POSE, SET_HEAD)", "deg", NAN, {}, {}, {}};

  Gathered(const recording::Recording& r, const state::Body& b) : body(b), ls(lags(b.numbers)) {
    joints.told_ms = b.numbers.sources.board.lag_ms;
    joints.said.resize(ls.size());
    cross::BoardClock clock;
    state::Sent sent;
    state::Reading reading;
    for (const recording::Item& i : r.items()) {
      if ((i.flags & recording::Item::kOld) && i.msg != KILO_MSG_IMU_RAW) continue;
      if (i.kind == KILO_WALK_RECORD_TX) {
        sent.on_sent((uint64_t)i.t_us, i.msg, r.payload(i), (uint8_t)i.len, reading);
      } else if (i.kind == KILO_WALK_RECORD_MOTION) {
        motions.push_back(r.as<kilo_rec_motion_t>(i));
      } else if (i.kind == KILO_WALK_RECORD_FRAME) {
        const auto f = r.as<kilo_rec_frame_t>(i);
        frames.push_back({f.seq, (int64_t)((uint64_t)f.t_us_hi << 32 | f.t_us_lo)});
      } else if (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_TELEMETRY) {
        reading.heard_us = (uint64_t)i.t_us;
        reading.count++;
        reading.t = r.as<kilo_telemetry_t>(i);
        if (reading.failed()) continue;
        streams::BoardClock::run(body, reading, &clock);
        cross::time_reading(clock, &reading);
        sent.on_reading(reading);
        read(reading, clock, sent);
        const double board = (double)clock.clock.tick() * KILO_TICK_MS / 1000;
        if (!board_s.empty() && board < board_s.back()) board_s.clear(), mind_s.clear(), late_ms.clear();
        board_s.push_back(board), mind_s.push_back((double)clock.taken_us / 1e6);
        late_ms.push_back((double)(reading.heard_us - reading.at_us) / 1000);
      } else if (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_IMU_RAW && reading.count > 0) {
        cross::Sample s[KILO_IMU_SAMPLES_MAX];
        const int n = cross::samples_of(body.numbers, r.payload(i), i.len, clock, s);
        for (int k = 0; k < n; k++) add(s[k]);
      } else if (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_JOINTS && reading.count > 0) {
        cross::Joints j;
        j.m = r.as<kilo_joints_t>(i);
        joint(j, reading, sent);
        state::Moment stand;
        engine::posture_moment(KILO_POSTURE_STAND, &stand);
        double off = 0;
        for (int k = state::Sent::kHead; k < cross::kDriven; k++)  // (his legs' joints: after the head's and the tail's)
          off = j.m.angle[k] == cross::kNoKey ? INFINITY : std::max(off, fabs(j.m.angle[k] - stand.joint[k]) / 16.0);
        legs.push_back({(int64_t)i.t_us, off});
      } else if (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_BATTERY_RAW) {
        pack_counts.push_back(r.as<kilo_battery_raw_t>(i).pack_counts);
      }
    }
  }

  void add(const cross::Sample& s) {
    if (s.older) return cross::put_older(&samples, s);
    if (!samples.empty() && s.at_us <= samples.back().at_us + KILO_TICK_MS * 500) {  // the same tick's, or time went back
      if (s.raw && s.tick == samples.back().tick) samples.back() = s;
      return;
    }
    samples.push_back(s);
  }

  void read(const state::Reading& r, const cross::BoardClock& clock, const state::Sent& sent) {
    const int64_t at = clock.taken_us, tick = clock.clock.tick();
    add(cross::sample_of(r.t, tick, at));
    if (!attitudes.empty() && at <= attitudes.back().at_us) return;
    attitudes.push_back({at, r.t.pitch / 16.0, r.t.roll / 16.0, (r.t.flags & KILO_TELEMETRY_FLAGS_STREAM) != 0});
    double pan[2], tilt[2];
    // (as the model's servos alone have the head follow: how much later it really is is what the pairs of the head measure)
    cross::head_turned(body, sent, (double)tick, (double)tick, pan, tilt, 0);
    const double behind = (body.servo_lag_ms + body.servo_tau_ms) / KILO_TICK_MS;
    const state::Sent::Own own = sent.at((uint16_t)(tick - (int64_t)(behind + 0.5)));
    const uint8_t both = 1u << state::Sent::kPan | 1u << state::Sent::kTilt;
    ways.push_back({at, pan[0], tilt[0], own.ahead_mm, (own.given & both) == both && !state::servos_off(r.t), state::streams(r.t)});
    const state::Beam beam = state::beam_of(body, r.t.pitch / 16.0, r.t.roll / 16.0, {pan[0], tilt[0]});
    const state::FloorEcho floor = state::floor_seen(body, r, sent, beam);
    range.feed((double)at / 1e6, r.t, floor.from, 0, floor.far);
    if (range.reading()) ranges.push_back({at, beam.left, beam.down, (double)range.raw()});
    if (range.fresh())
      sounded.push_back({at, (double)range.raw(), pan[0], tilt[0], r.t.pitch / 16.0, r.t.roll / 16.0,
                         cross::height_at(body, sent, r, r.t.tick, r.t.pitch / 16.0 - body.imu_pitch_deg, r.t.roll / 16.0 - body.imu_roll_deg),
                         ways.back().held, ways.back().stream});
  }

  // A joint the keys move, where the board adds nothing of its own.
  void joint(const cross::Joints& j, const state::Reading& r, const state::Sent& sent) {
    if (r.t.tick != j.m.tick || !(r.t.flags & KILO_TELEMETRY_FLAGS_STREAM) || r.t.limited || r.t.corr_pitch || r.t.corr_roll) return;
    std::vector<std::array<double, cross::kDriven>> by(ls.size());
    for (size_t l = 0; l < ls.size(); l++) {
      const double t = (double)j.m.tick - ls[l] / KILO_TICK_MS;
      const int64_t t0 = (int64_t)floor(t);
      double a[cross::kDriven], b[cross::kDriven];
      const bool any = cross::joints_by_keys(body, sent, (uint16_t)t0, true, a) && cross::joints_by_keys(body, sent, (uint16_t)(t0 + 1), true, b);
      for (int k = 0; k < cross::kDriven; k++)
        by[l][(size_t)k] = !any || a[k] == cross::kNoKey || b[k] == cross::kNoKey ? NAN : (a[k] + (t - (double)t0) * (b[k] - a[k])) / 16;
    }
    for (int k = 0; k < cross::kDriven; k++) {
      double lo = INFINITY, hi = -INFINITY;
      for (size_t l = 0; l < ls.size(); l++)
        if (fabs(ls[l]) <= body.numbers.loops.cross.gap_ms) lo = std::min(lo, by[l][(size_t)k]), hi = std::max(hi, by[l][(size_t)k]);
      if (!(hi - lo >= body.numbers.loops.cross.least_deg) || j.m.angle[k] == cross::kNoKey) continue;
      joints.at_s.push_back((double)r.at_us / 1e6);
      joints.seen.push_back(j.m.angle[k] / 16.0);
      for (size_t l = 0; l < ls.size(); l++) joints.said[l].push_back(by[l][(size_t)k]);
    }
  }
};

}  // namespace learn
}  // namespace kilo

#endif
