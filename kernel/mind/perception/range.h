// range: how far off what is ahead of his nose is: one percept, the one filter of the distance sensor and the
// one definition of the zones, part of what the stage state_estimate makes (Kilo::now.sensed.range,
// state/sensed.h), which knows where the floor is in view and is told how much room his walk needs. The guard
// (guard/guard.h) acts on the zones; the percepts (perception/percepts.h) make their events of it.
// Its numbers: spec [loops.range].
//
// 1. The filter. The board measures every 80 ms (12.5 Hz, TELEMETRY flag DIST_FRESH). Only fresh readings
//    count. No echo (0) or a reading beyond max_mm is not a reading; one at or beyond where the beam
//    meets the floor is the floor, not a reading (a hand closer than the floor still counts). The range is
//    the median of the readings of the last window_s (at most 3), and needs min_readings of them:
//    one short echo never acts. Without a reading for stale_s there is no range, except right after
//    something near: then no echo means closer than the sensor measures, and the range holds for
//    close_hold_s. What the sensor reads whether it is the floor or not is kept beside it, through the same
//    median (echo()): lying, that is the floor under his nose.
// 2. The zones, each with its hysteresis, followed on every reading:
//    - ahead: as walking forward needs it. RED is near: below near_mm (left above near_exit_mm). BLUE below
//      the room his walk needs (the feeder's ahead_mm, at least ahead_min_mm; left ahead_exit_mm above it);
//    - stand: not walking forward he does not move into it, so closer. BLUE below stand_blue_mm (left above
//      it + stand_blue_exit_mm), RED below stand_red_mm (left above stand_red_exit_mm). The sensor reads down to
//      about 30 mm (lying it reads the floor at 55-63 mm), so RED there is read, not guessed;
//    - clear: nothing closer than clear_mm (left below clear_exit_mm), or nothing seen for clear_no_echo_s.
#ifndef KILO_MIND_PERCEPTION_RANGE_H
#define KILO_MIND_PERCEPTION_RANGE_H
#include <stdint.h>
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace perception {

enum class Zone : uint8_t { Green = KILO_GUARD_ZONE_GREEN, Blue = KILO_GUARD_ZONE_BLUE, Red = KILO_GUARD_ZONE_RED };
const char* zone_name(Zone z);
// The zone for a filtered range (has false: none) at thresholds blue, red; BLUE is left above
// blue + blue_exit, RED above red_exit.
Zone next_zone(Zone now, bool has, double mm, double blue, double red, double blue_exit, double red_exit);

// What the last fresh reading was.
enum class Seen : uint8_t { None, Reading, NoEcho, TooFar, Floor };
const char* seen_name(Seen s);

class Range {
 public:
  // The model's numbers: [loops.range] and [model.sensor].
  explicit Range(const ModelNumbers& n) : n_(n.loops.range), sensor_(n.model.sensor) {}
  // A reading of the sensor that is one: an echo came, from no further than it measures.
  static bool is_echo(const ModelNumbers::Loops::Range& n, uint16_t raw_mm) { return raw_mm != 0 && raw_mm <= n.max_mm; }
  // What a TELEMETRY read of it, when that is new and an echo, for whoever holds each reading against something of
  // its own (the estimator: the map) and not the range.
  static bool echo_of(const ModelNumbers::Loops::Range& n, const kilo_telemetry_t& m, uint16_t* mm);
  // Where the beam meets the floor when it is tilted down_deg below level: 0 when it does not (sensor
  // ultrasonic_floor_tilt_deg or less); readings from the return on are the floor (the sensor
  // ultrasonic_height_mm above it standing).
  double floor_from(double tilt_down_deg) const { return floor_from(n_, sensor_, tilt_down_deg, sensor_.ultrasonic_height_mm); }
  // ... with the sensor height_mm above the floor (the grid's: his head as he holds it now).
  static double floor_from(const ModelNumbers::Loops::Range& n, const ModelNumbers::Model::Sensor& sensor, double tilt_down_deg, double height_mm);
  // The same by the beam's cone ([model.sensor] ultrasonic_cone_deg): the floor comes into the beam where the cone's near rim
  // meets it, nearer than the axis does. The grid of the floor (map/grid.h) goes by this one; the range above, and so the
  // guard, by the axis. Which of the two his sensor does is not measured (docs/known-gaps-worklist.md, item 516).
  static double floor_rim_from(const ModelNumbers::Loops::Range& n, const ModelNumbers::Model::Sensor& sensor, double tilt_down_deg, double height_mm);
  // One TELEMETRY: from where on a reading of the sensor is the floor (0: no floor in view; < 0: every reading), and
  // the room a forward walk needs now. t in seconds.
  void feed(double t, const kilo_telemetry_t& m, double floor_mm, double ahead_mm);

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

  // The last feed brought a reading, raw() mm: an echo, not the floor's, near enough to be one. (Whoever needs the moment
  // of it and not the range: learn/lag.h.)
  bool reading() const { return fresh_ && last_ == Seen::Reading; }
  uint16_t raw() const { return raw_; }
  Seen last() const { return last_; }
  bool close_hold() const { return hold_; }  // no echo after something near: holding the range
  uint32_t readings() const { return readings_; }
  uint32_t dropouts() const { return dropouts_; }
  uint32_t floor_ignored() const { return floor_; }
  const ModelNumbers::Loops::Range& numbers() const { return n_; }

 private:
  void filter(double t, uint16_t raw_mm, bool fresh, double floor_mm);

  // The median of the readings of the last window_s, at most three; it needs min_readings.
  struct Median {
    struct Pt {
      double t, mm;
    };
    Pt pts[3] = {};
    int n = 0;
    double mm = 0, at = 0;  // the last median, and the time of the last reading in it
    bool any = false;       // there has been one
    void age(double t, double window_s);  // readings older than the window leave it
    void add(double t, double reading);
    bool settle(int min_readings);        // true: a median now
  };
  ModelNumbers::Loops::Range n_;
  ModelNumbers::Model::Sensor sensor_;
  Median ranged_, echo_;  // what is ahead, the floor left out; every echo
  bool has_ = false;
  double mm_ = 0;
  uint16_t raw_ = 0;
  bool fresh_ = false;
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
