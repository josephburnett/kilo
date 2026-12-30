// A run made of numbers: Kilo standing, looking about, walking and turning on a made floor, with everything exact. What he does
// is a Plan; where he then is at every moment is worked out by the mind's own code on the one model (the walk's solver and
// its sway, engine/solve.h and sway.h: how his feet push him, how he rocks and turns; the board's rules for the head as the servos answer,
// state/pose.h), and that is the truth, to be asked at any time. What his sources read of it is made from the truth:
// the gyro's samples, the attitude, the keys sent; the distance sensor's from a room (made_scene.h). The errors of the
// sources and of his steps are numbers of Off, none unless said.
//
//   made::Plan plan;
//   plan.look(30, 0, 60).stand(2).walk(6, 60).turn(4, true);
//   made::Run run(body, plan);
//   run.where(t_us), run.head(t_us)    // the truth (state/view.h), from run.from_us() to run.to_us()
//   run.records()                      // the body link's frames, as the mind records them
//
// The time is the mind's; the board's tick k is taken at from_us() + k * 20 ms.
#ifndef KILO_HOST_MADE_RUN_H
#define KILO_HOST_MADE_RUN_H
#include <stdint.h>
#include <string>
#include <vector>
#include "state/kilo.h"
#include "state/view.h"

namespace made {

using kilo::state::Head;
using kilo::state::P3;
using kilo::state::Where;

struct Act {
  enum Kind { STAND, WALK, TURN, LOOK } kind;
  double s = 0;                            // LOOK: none, what comes after it goes on meanwhile
  const char* gait = "walk";
  double speed = 0, steer = 0;             // mm/s (< 0: the gait's own), -1 to 1, + left
  bool left = false;
  double pan = 0, tilt = 0, dps = 0;       // LOOK: degrees + left, nose up; how fast the board takes it there
};
struct Plan {
  std::vector<Act> acts;
  Plan& stand(double s);
  Plan& walk(double s, double mm_s, double steer = 0, const char* gait = "walk");
  Plan& turn(double s, bool left, const char* gait = "walk");
  Plan& look(double pan, double tilt, double dps = 60);
};

// How far the sources and his steps are off, all exact as they stand.
struct Off {
  double ground = 1, turn = 1;       // he goes this share of what the model says his feet carry him, and turns
  double gyro_dps[3] = {0, 0, 0};    // pitch, roll, yaw: what it reads when nothing turns
  double gyro_noise_dps = 0;         // each sample's own, rms
  double range_noise_mm = 0;
  // A weak echo of a floor is timed some whole waves late (kWaveMm each): this share of a floor's echoes read later, by
  // one wave up to as many as come to floor_late_most_mm.
  double floor_late_share = 0, floor_late_most_mm = 0;
  uint32_t seed = 1;                 // of the noise
};

struct Record {
  int64_t t_us;
  uint8_t kind;                      // enum walk_record
  std::string payload;
};

class Run {
 public:
  static constexpr int64_t kBegins = 5000000;  // the mind's clock at the board's first tick here
  static constexpr uint16_t kTick0 = 1000;     // ... which has this number: the board has been up a while
  static constexpr int64_t kTickUs = KILO_TICK_MS * 1000;
  static constexpr int64_t kSampleUs = 200, kKeyUs = 1000;  // TELEMETRY is read at its tick; the samples and the keys so much after

  Run(const kilo::state::Body& body, const Plan& plan, const Off& off = Off());
  const kilo::state::Body& body() const { return body_; }
  const Off& off() const { return off_; }

  int64_t from_us() const { return kBegins; }
  int64_t to_us() const { return kBegins + (int64_t)(ticks_ - 1) * kTickUs; }
  Where where(int64_t t_us) const;
  Head head(int64_t t_us) const;
  bool walking(int64_t t_us) const;  // the keys of a walk have him

  // In time order: HELLO, SET_POSTURE, SET_HEAD, POSE, TELEMETRY, IMU_RAW, each with its link header as in RX and TX. The
  // TELEMETRYs have no echo until a scene has given them one (made_scene.h Scene::echoes()).
  std::vector<Record>& records() { return records_; }
  const std::vector<Record>& records() const { return records_; }

 private:
  void go(const Plan& plan);
  void say();
  const kilo::state::Body& body_;
  Off off_;
  int ticks_ = 0;
  struct Key {
    int tick;                        // sent in this tick
    uint8_t type;
    std::string payload;
  };
  std::vector<Key> keys_;
  std::vector<Where> where_;         // at each tick, and some past the end
  std::vector<uint8_t> walks_;
  std::vector<Head> head_;
  std::vector<Record> records_;
};

// Even-tempered random numbers that are the same everywhere.
class Dice {
 public:
  explicit Dice(uint64_t seed) : x_(seed * 0x9E3779B97F4A7C15ull + 0xD1B54A32D192ED03ull) {}
  uint32_t next() {
    x_ ^= x_ >> 12, x_ ^= x_ << 25, x_ ^= x_ >> 27;
    return (uint32_t)((x_ * 0x2545F4914F6CDD1Dull) >> 32);
  }
  double even() { return next() / 4294967296.0; }            // 0 to 1
  double between(double a, double b) { return a + (b - a) * even(); }
  double bell() {                                             // twelve even ones less six: near enough a bell curve of width 1
    double s = -6;
    for (int i = 0; i < 12; i++) s += even();
    return s;
  }

 private:
  uint64_t x_;
};

}  // namespace made

#endif
