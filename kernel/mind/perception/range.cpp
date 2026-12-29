#include "perception/range.h"
#include "util/dmath.h"

namespace kilo {
namespace perception {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

const char* zone_name(Zone z) {
  switch (z) {
    case Zone::Blue: return "blue";
    case Zone::Red: return "red";
    default: return "green";
  }
}

const char* seen_name(Seen s) {
  switch (s) {
    case Seen::Reading: return "reading";
    case Seen::NoEcho: return "no-echo";
    case Seen::TooFar: return "too-far";
    case Seen::Floor: return "floor";
    default: return "none";
  }
}

double Range::floor_from(const ModelNumbers::Loops::Range& n, const ModelNumbers::Model::Sensor& sensor, double down, double height_mm) {
  if (down <= sensor.ultrasonic_floor_tilt_deg) return 0;
  return n.floor_share * height_mm / d_sin(down * kPi / 180.0);
}

double Range::floor_rim_from(const ModelNumbers::Loops::Range& n, const ModelNumbers::Model::Sensor& sensor, double down, double height_mm) {
  if (down <= sensor.ultrasonic_floor_tilt_deg) return 0;
  const double rim = down + sensor.ultrasonic_cone_deg;
  return n.floor_share * height_mm / (rim < 90 ? d_sin(rim * kPi / 180.0) : 1);
}

Zone next_zone(Zone now, bool has, double mm, double blue, double red, double blue_exit, double red_exit) {
  if (!has) return Zone::Green;
  if (now == Zone::Red && mm <= red_exit) return Zone::Red;
  if (mm < red) return Zone::Red;
  if (now != Zone::Green && mm <= blue + blue_exit) return Zone::Blue;
  if (mm < blue) return Zone::Blue;
  return Zone::Green;
}

void Range::Median::age(double t, double window_s) {
  int k = 0;
  for (int i = 0; i < n; i++)
    if (t - pts[i].t <= window_s) pts[k++] = pts[i];
  n = k;
}

void Range::Median::add(double t, double reading) {
  if (n == 3) {
    pts[0] = pts[1];
    pts[1] = pts[2];
    n = 2;
  }
  pts[n++] = {t, reading};
}

bool Range::Median::settle(int min_readings) {
  if (n < min_readings) return false;
  const double a = pts[0].mm, b = pts[1].mm;
  if (n == 2) {
    mm = a > b ? a : b;  // both must be close: the farther counts
  } else {
    const double c = pts[2].mm;
    mm = a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
  }
  at = pts[n - 1].t;
  any = true;
  return true;
}

void Range::filter(double t, uint16_t raw_mm, bool fresh, double floor_mm) {
  renewed_ = false;
  ranged_.age(t, n_.window_s);
  echo_.age(t, n_.window_s);
  if (fresh) {
    raw_ = raw_mm;
    const bool none = !is_echo(n_, raw_mm);
    if (!none) echo_.add(t, raw_mm);
    if (none) {
      dropouts_++;
      last_ = raw_mm == 0 ? Seen::NoEcho : Seen::TooFar;
      // right after something very close, no echo is closer than the sensor measures: the range holds
      if (has_ && mm_ < n_.near_mm && !hold_) {
        hold_ = true;
        hold_until_ = t + n_.close_hold_s;
      }
    } else if (floor_mm < 0 || (floor_mm > 0 && raw_mm >= floor_mm)) {
      floor_++;
      last_ = Seen::Floor;
    } else {
      readings_++;
      last_ = Seen::Reading;
      hold_ = false;
      ranged_.add(t, raw_mm);
    }
  }
  echo_.settle(n_.min_readings);
  if (hold_ && t >= hold_until_) hold_ = false;
  if (ranged_.settle(n_.min_readings)) {
    mm_ = ranged_.mm;
    has_ = true;
    renewed_ = reading();
  } else if (hold_) {
    // no echo after something very close: the last range holds (close_hold_s)
  } else if (ranged_.n == 0 || (has_ && t - ranged_.pts[ranged_.n - 1].t > n_.stale_s)) {
    has_ = false;
  }
  // one reading left in the window: the last range holds until stale_s
}

bool Range::echo_of(const ModelNumbers::Loops::Range& n, const kilo_telemetry_t& m, uint16_t* mm) {
  *mm = m.dist_mm;
  return (m.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) != 0 && is_echo(n, *mm);
}

void Range::feed(double t, const kilo_telemetry_t& m, double floor_mm, double ahead_mm) {
  fresh_ = (m.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) != 0;
  if (!started_) {
    started_ = true;
    seen_t_ = t;
  }
  uint16_t raw = 0;
  echo_of(n_, m, &raw);
  filter(t, raw, fresh_, floor_mm);
  ahead_ = next_zone(ahead_, has_, mm_, ahead_mm, n_.near_mm, n_.ahead_exit_mm, n_.near_exit_mm);
  stand_ = next_zone(stand_, has_, mm_, n_.stand_blue_mm, n_.stand_red_mm, n_.stand_blue_exit_mm, n_.stand_red_exit_mm);
  if (reading()) seen_t_ = t;
  if (has_) clear_ = clear_ ? mm_ >= n_.clear_exit_mm : mm_ > n_.clear_mm;
  else if (t - seen_t_ >= n_.clear_no_echo_s) clear_ = true;
}

}  // namespace perception
}  // namespace kilo
