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

double floor_from_mm(const planner::BodyModel& m, double down) {
  if (down <= m.sensor.floor_tilt_deg) return 0;
  return kFloorShare * m.sensor.height_mm / d_sin(down * kPi / 180.0);
}

Zone next_zone(Zone now, bool has, double mm, double blue, double red, double blue_exit, double red_exit) {
  if (!has) return Zone::Green;
  if (now == Zone::Red && mm <= red_exit) return Zone::Red;
  if (mm < red) return Zone::Red;
  if (now != Zone::Green && mm <= blue + blue_exit) return Zone::Blue;
  if (mm < blue) return Zone::Blue;
  return Zone::Green;
}

void Range::filter(double t, uint16_t raw_mm, bool fresh, double floor_mm) {
  renewed_ = false;
  // the window: readings older than kRangeWindowS leave it
  int k = 0;
  for (int i = 0; i < n_; i++)
    if (t - pts_[i].t <= kRangeWindowS) pts_[k++] = pts_[i];
  n_ = k;
  if (fresh) {
    raw_ = raw_mm;
    if (raw_mm == 0 || raw_mm > kRangeMaxMm) {
      dropouts_++;
      last_ = raw_mm == 0 ? Seen::NoEcho : Seen::TooFar;
      // right after something very close, no echo is closer than the sensor measures: the range holds
      if (has_ && mm_ < kNearMm && !hold_) {
        hold_ = true;
        hold_until_ = t + kCloseHoldS;
      }
    } else if (floor_mm < 0 || (floor_mm > 0 && raw_mm >= floor_mm)) {
      floor_++;
      last_ = Seen::Floor;
    } else {
      readings_++;
      last_ = Seen::Reading;
      hold_ = false;
      if (n_ == 3) {
        pts_[0] = pts_[1];
        pts_[1] = pts_[2];
        n_ = 2;
      }
      pts_[n_++] = {t, (double)raw_mm};
    }
  }
  if (hold_ && t >= hold_until_) hold_ = false;
  if (n_ >= kRangeReadings) {
    double a = pts_[0].mm, b = pts_[1].mm;
    if (n_ == 2) {
      mm_ = a > b ? a : b;  // both must be close: the farther counts
    } else {
      double c = pts_[2].mm;
      mm_ = a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
    }
    has_ = true;
    renewed_ = last_ == Seen::Reading && fresh;
  } else if (hold_) {
    // no echo after something very close: the last range holds (kCloseHoldS)
  } else if (n_ == 0 || (has_ && t - pts_[n_ - 1].t > kRangeStaleS)) {
    has_ = false;
  }
  // one reading left in the window: the last range holds until kRangeStaleS
}

void Range::feed(double t, uint16_t raw_mm, bool fresh, double floor_mm, double ahead_mm) {
  if (!started_) {
    started_ = true;
    seen_t_ = t;
  }
  filter(t, raw_mm, fresh, floor_mm);
  ahead_ = next_zone(ahead_, has_, mm_, ahead_mm, kNearMm);
  stand_ = next_zone(stand_, has_, mm_, kStandBlueMm, kStandRedMm, kStandBlueExitMm, kStandRedExitMm);
  if (fresh && last_ == Seen::Reading) seen_t_ = t;
  if (has_) clear_ = clear_ ? mm_ >= kClearExitMm : mm_ > kClearMm;
  else if (t - seen_t_ >= kClearNoEchoS) clear_ = true;
}

}  // namespace perception
}  // namespace kilo
