#include "remote/client.h"
#include "util/dmath.h"
#include "util/str.h"

namespace kilo {

int posture_code(const char* name) {
  static const struct {
    const char* name;
    uint8_t code;
  } kNames[] = {{"limp", KILO_POSTURE_LIMP},     {"rest", KILO_POSTURE_REST},   {"stand", KILO_POSTURE_STAND},
                {"sit", KILO_POSTURE_SIT},       {"balance", KILO_POSTURE_STAND}, {"stance", KILO_POSTURE_STANCE},
                {"calib", KILO_POSTURE_CALIB},   {"zero", KILO_POSTURE_ZERO}};
  for (const auto& n : kNames)
    if (str_eq(name, n.name)) return n.code;
  return -1;
}

bool client_set_balance(SerialLink& link, bool enable, double kp) {
  double q = d_round(kp * 256.0);
  if (!(q >= 0 && q <= 255) || link.state().proto_ok == 0) return false;
  kilo_set_balance_t b = {(uint8_t)(enable ? 1 : 0), (uint8_t)q, KILO_BALANCE_KD_MS, KILO_BALANCE_DEADBAND_DEG,
                          KILO_BALANCE_MAX_CORR_DEG};
  return link.set_goal(KILO_MSG_SET_BALANCE, (const uint8_t*)&b, sizeof b);
}

bool client_look(SerialLink& link, double pan_deg, double tilt_deg) {
  const double lim = to_a16((double)KILO_HEAD_MAX_DEG);
  double pan = d_round(to_a16(pan_deg)), tilt = d_round(to_a16(tilt_deg));
  if (!(pan >= -lim && pan <= lim && tilt >= -lim && tilt <= lim) || link.state().proto_ok == 0) return false;
  kilo_set_head_t h = {0, KILO_HEAD_MODE_HOLD, (int16_t)pan, (int16_t)tilt, KILO_HEAD_NOT_HELD, KILO_HEAD_SPEED_DPS};
  return link.set_goal(KILO_MSG_SET_HEAD, (const uint8_t*)&h, sizeof h);
}

}  // namespace kilo
