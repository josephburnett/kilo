// range: how far off what is ahead of his nose is: one percept, the one filter of the distance sensor and the
// one definition of the zones, held in Kilo::now.range (state/kilo.h). The guard (guard/guard.h) feeds it,
// for it knows where the floor is in view and how much room his walk needs, and acts on the zones; the
// percepts (perception/ultrasonic.h) make their events of it. Its numbers: spec [loops.range].
//
// 1. The filter. The board measures every 80 ms (12.5 Hz, TELEMETRY flag DIST_FRESH). Only fresh readings
//    count. No echo (0) or a reading beyond kRangeMaxMm is not a reading; one at or beyond where the beam
//    meets the floor is the floor, not a reading (a hand closer than the floor still counts). The range is
//    the median of the readings of the last kRangeWindowS (at most 3), and needs kRangeReadings of them:
//    one short echo never acts. Without a reading for kRangeStaleS there is no range, except right after
//    something near: then no echo means closer than the sensor measures, and the range holds for
//    kCloseHoldS. What the sensor reads whether it is the floor or not is kept beside it, through the same
//    median (echo()): lying, that is the floor under his nose.
// 2. The zones, each with its hysteresis, followed on every reading:
//    - ahead: as walking forward needs it. RED is near: below kNearMm (left above kNearExitMm). BLUE below
//      the room his walk needs (the feeder's ahead_mm, at least kAheadMinMm; left kAheadExitMm above it);
//    - stand: not walking forward he does not move into it, so closer. BLUE below kStandBlueMm (left above
//      it + kStandBlueExitMm), RED below kStandRedMm (left above kStandRedExitMm). The sensor reads down to
//      about 30 mm (lying it reads the floor at 55-63 mm), so RED there is read, not guessed;
//    - clear: nothing closer than kClearMm (left below kClearExitMm), or nothing seen for kClearNoEchoS.
#ifndef KILO_MIND_PERCEPTION_RANGE_H
#define KILO_MIND_PERCEPTION_RANGE_H
#include <stdint.h>
#include "planner/model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace perception {

constexpr double kRangeMaxMm = KILO_LOOP_RANGE_MAX_MM;
constexpr double kRangeWindowS = KILO_LOOP_RANGE_WINDOW_S;
constexpr int kRangeReadings = KILO_LOOP_RANGE_MIN_READINGS;
constexpr double kRangeStaleS = KILO_LOOP_RANGE_STALE_S;
constexpr double kFloorShare = KILO_LOOP_RANGE_FLOOR_SHARE;
constexpr double kCloseHoldS = KILO_LOOP_RANGE_CLOSE_HOLD_S;
constexpr double kNearMm = KILO_LOOP_RANGE_NEAR_MM;
constexpr double kNearExitMm = KILO_LOOP_RANGE_NEAR_EXIT_MM;
constexpr double kAheadMinMm = KILO_LOOP_RANGE_AHEAD_MIN_MM;
constexpr double kAheadExitMm = KILO_LOOP_RANGE_AHEAD_EXIT_MM;
constexpr double kStandBlueMm = KILO_LOOP_RANGE_STAND_BLUE_MM;
constexpr double kStandBlueExitMm = KILO_LOOP_RANGE_STAND_BLUE_EXIT_MM;
constexpr double kStandRedMm = KILO_LOOP_RANGE_STAND_RED_MM;
constexpr double kStandRedExitMm = KILO_LOOP_RANGE_STAND_RED_EXIT_MM;
constexpr double kClearMm = KILO_LOOP_RANGE_CLEAR_MM;
constexpr double kClearExitMm = KILO_LOOP_RANGE_CLEAR_EXIT_MM;
constexpr double kClearNoEchoS = KILO_LOOP_RANGE_CLEAR_NO_ECHO_S;

enum class Zone : uint8_t { Green = KILO_GUARD_ZONE_GREEN, Blue = KILO_GUARD_ZONE_BLUE, Red = KILO_GUARD_ZONE_RED };
const char* zone_name(Zone z);
// The zone for a filtered range (has false: none) at thresholds blue, red; BLUE is left above
// blue + blue_exit, RED above red_exit.
Zone next_zone(Zone now, bool has, double mm, double blue, double red, double blue_exit = kAheadExitMm,
               double red_exit = kNearExitMm);

// Where the beam meets the floor when it is tilted down_deg below level: 0 when it does not (the body's
// sensor.floor_tilt_deg or less); readings from the return on are the floor (the sensor sensor.height_mm
// above it standing, spec [model.sensor]).
double floor_from_mm(const planner::BodyModel& m, double tilt_down_deg);

// What the last fresh reading was.
enum class Seen : uint8_t { None, Reading, NoEcho, TooFar, Floor };
const char* seen_name(Seen s);

class Range {
 public:
  // One TELEMETRY: its range, whether it is a new reading, from where on a reading is the floor (0: no floor
  // in view; < 0: every reading), and the room a forward walk needs now. t in seconds.
  void feed(double t, uint16_t raw_mm, bool fresh, double floor_mm, double ahead_mm = kAheadMinMm);

  bool has() const { return has_; }
  double mm() const { return mm_; }
  Zone ahead() const { return ahead_; }
  Zone stand() const { return stand_; }
  bool near() const { return ahead_ == Zone::Red; }
  bool clear() const { return clear_; }
  // The last feed brought a new reading into the range.
  bool renewed() const { return renewed_; }
  // The median of what the sensor read, the floor included, up to its last echo; false: none in the last
  // within_s before t.
  bool echo(double t, double within_s, double* mm) const {
    *mm = echo_.mm;
    return echo_.any && t - echo_.at <= within_s;
  }

  uint16_t raw() const { return raw_; }
  Seen last() const { return last_; }
  bool close_hold() const { return hold_; }  // no echo after something near: holding the range
  uint32_t readings() const { return readings_; }
  uint32_t dropouts() const { return dropouts_; }
  uint32_t floor_ignored() const { return floor_; }

 private:
  void filter(double t, uint16_t raw_mm, bool fresh, double floor_mm);

  // The median of the readings of the last kRangeWindowS, at most three; it needs kRangeReadings.
  struct Median {
    struct Pt {
      double t, mm;
    };
    Pt pts[3] = {};
    int n = 0;
    double mm = 0, at = 0;  // the last median, and the time of the last reading in it
    bool any = false;       // there has been one
    void age(double t);     // readings older than the window leave it
    void add(double t, double reading);
    bool settle();          // true: a median now
  };
  Median ranged_, echo_;  // what is ahead, the floor left out; every echo
  bool has_ = false;
  double mm_ = 0;
  uint16_t raw_ = 0;
  uint32_t readings_ = 0, dropouts_ = 0, floor_ = 0;
  Seen last_ = Seen::None;
  bool hold_ = false;
  double hold_until_ = 0;
  bool renewed_ = false;
  Zone ahead_ = Zone::Green, stand_ = Zone::Green;
  bool clear_ = false;
  bool started_ = false;
  double seen_t_ = 0;  // the last reading (before any: the first feed)
};

}  // namespace perception
}  // namespace kilo

#endif
