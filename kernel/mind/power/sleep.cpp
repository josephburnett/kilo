#include "power/sleep.h"
#include "remote/keys.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/str.h"

namespace kilo {
namespace power {

namespace {

// The battery trend's state: asleep or not (Drowsy is 30 s of awake).
uint8_t trend_state(State s) { return s == State::Asleep ? (uint8_t)State::Asleep : (uint8_t)State::Awake; }

// "12 min 3 s", "45 s", "2 h 5 min"
void duration(char* out, uint32_t n, uint64_t us) {
  unsigned s = (unsigned)(us / 1000000u);
  if (s >= 3600) format(out, n, "%u h %u min", s / 3600, s / 60 % 60);
  else if (s >= 60) format(out, n, "%u min %u s", s / 60, s % 60);
  else format(out, n, "%u s", s);
}

// mV/min x 10 as "-8.4", "?" for none
void tenths(char* out, uint32_t n, int32_t x10) {
  if (x10 == BatteryTrend::kNoTrend) {
    format(out, n, "?");
    return;
  }
  format_fixed(out, n, x10, 1);
}

}  // namespace

const char* state_name(State s) {
  switch (s) {
    case State::Awake: return "awake";
    case State::Drowsy: return "drowsy";
    case State::Asleep: return "asleep";
  }
  return "?";
}

const char* net_name(Net n) {
  switch (n) {
    case Net::On: return "on";
    case Net::Save: return "save";
    case Net::Look: return "look";
  }
  return "?";
}

Sleep::Sleep(SerialLink& link, request::Requests& requests, Clock& clock, Log& log, const Battery& battery,
             const ModelNumbers::Loops::Sleep& n)
    : num_(n), link_(link), req_(requests), clock_(clock), log_(log), battery_(battery) {}

uint64_t Sleep::time_in_us(State s) const {
  uint64_t t = time_us_[(int)s];
  if (s == state_) t += clock_.now_us() - since_us_;
  return t;
}

void Sleep::set_state(State s, uint64_t now) {
  if (s == state_) return;
  bool was_asleep = asleep();
  time_us_[(int)state_] += now - since_us_;
  since_us_ = now;
  state_ = s;
  req_.mode(KILO_ACTIVITY_ASLEEP, asleep());
  if (was_asleep != asleep()) trend_.state_changed(now, trend_state(s));
}

void Sleep::key(uint16_t arg, bool acts) {
  if (!enabled_) return;
  uint64_t now = clock_.now_us();
  idle_on_ = false;  // any key at all: lying idle starts again
  // null for a held key's repeat, another remote's key, or a key the mind does not act on now
  const remote::Key* k = acts ? remote::action_for(arg) : nullptr;
  bool a7 = k != nullptr && k->kind == remote::Kind::Posture && str_eq(k->name, "rest");
  bool moves = k != nullptr && !a7 &&
               (k->kind == remote::Kind::Posture || k->kind == remote::Kind::Gait || k->kind == remote::Kind::Turn ||
                k->kind == remote::Kind::Speed ||  // B7 / B5 from standing start a walk
                k->kind == remote::Kind::Behaviour || k->kind == remote::Kind::Trick ||
                k->kind == remote::Kind::Righting);
  char why[24];
  format(why, sizeof why, "key:%s%s", k != nullptr ? k->grid : "?", remote::key_repeat(arg) ? "_repeat" : "");
  if (k == nullptr && !remote::key_repeat(arg)) {
    const remote::Key* any = remote::key_for(remote::key_command(arg));
    if (any != nullptr) format(why, sizeof why, "key:%s", any->grid);
  }
  if (a7) {
    // the remote rests him (again): the servos on until he lies still, then LIMP
    bool was_limp = limp_;
    limp_ = false;
    limp_pending_ = true;
    unmoved_since_us_ = now;
    if (state_ == State::Asleep) wake(State::Drowsy, why, now);
    else if (state_ == State::Awake) {
      set_state(State::Drowsy, now);
      logf(log_, LogLevel::Info,
           "power: A7: light sleep in %u s unless something happens; the servos off once he lies still (%u s)",
           (unsigned)(num_.after_ms / 1000), (unsigned)(num_.limp_ms / 1000));
    } else if (was_limp) {
      logf(log_, LogLevel::Info, "power: A7 again: REST, the servos off again once he lies still (%u s)",
           (unsigned)(num_.limp_ms / 1000));
    }
    quiet_since_us_ = now;
    flush_asked_ = false;
    return;
  }
  if (moves) {
    if (state_ == State::Awake) return;
    limp_ = false;
    limp_pending_ = false;
    if (state_ == State::Asleep) wake(State::Awake, why, now);
    else {
      set_state(State::Awake, now);
      logf(log_, LogLevel::Info, "power: light sleep called off (%s moves Kilo)", why);
    }
    return;
  }
  // a key that does nothing here: activity, the count starts again (the servos stay as they are)
  if (state_ == State::Awake) return;
  if (state_ == State::Asleep) wake(State::Drowsy, why, now);
  quiet_since_us_ = now;
  flush_asked_ = false;
}

bool Sleep::send_limp(const char* why) {
  bool ok = req_.ask(request::Request::goal(request::Asker::Sleep, KILO_POSTURE_LIMP, request::Check::Limp))
                .accepted;
  limp_pending_ = false;
  limp_ = ok;  // refused: enter() tries again
  limps_++;
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn,
       "power: %s: servos off (LIMP%s): inert until a key moves him", why, ok ? "" : ": REFUSED by the link");
  return ok;
}

// A posture goal on record other than REST or LIMP while nothing is busy: someone else (a laptop)
// posed him, so light sleep must not limp him later.
bool Sleep::posed_elsewhere() {
  const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
  return g != nullptr && g->len >= 2 && g->payload[1] != KILO_POSTURE_REST && g->payload[1] != KILO_POSTURE_LIMP;
}

void Sleep::call_off(const char* why, uint64_t now) {
  limp_ = false;
  limp_pending_ = false;
  if (state_ == State::Asleep) wake(State::Awake, why, now);
  else {
    set_state(State::Awake, now);
    logf(log_, LogLevel::Info, "power: light sleep called off (%s)", why);
  }
}

void Sleep::poll(const Activity& a) {
  uint64_t now = clock_.now_us();
  bool host = host_seen_ && a.host_events != host_events_;
  host_events_ = a.host_events;
  host_seen_ = true;
  if (hw_ != nullptr && now >= soc_next_us_) {
    soc_next_us_ = now + ms_to_us(num_.soc_every_ms);
    soc_ok_ = hw_->soc(&soc_);
  }
  if (battery_.readings() != trend_seen_) {
    trend_seen_ = battery_.readings();
    trend_.add(now, battery_.reading_mv(), trend_state(state_));
  }
  if (!enabled_ && !a.maintenance) {
    if (state_ != State::Awake) call_off("maintenance over", now);
    return;
  }
  if (a.maintenance && state_ == State::Awake && a.lying_rest) {
    set_state(State::Drowsy, now);
    limp_ = false;
    limp_pending_ = true;
    unmoved_since_us_ = quiet_since_us_ = now;
    flush_asked_ = false;
    logf(log_, LogLevel::Info, "power: maintenance: the servos off once he lies still (%u s)",
         (unsigned)(num_.limp_ms / 1000));
  }
  // nothing moving, and no laptop holding the body (it may pose him: the mind sends nothing under it)
  bool nothing_moves = !a.busy && !a.board_moving && !a.host_holds;
  switch (state_) {
    case State::Awake:
      // lying in REST with the servos on and nothing at all happening: asleep as after A7
      if (!a.lying_rest || !nothing_moves) {
        idle_on_ = false;
        break;
      }
      if (!idle_on_) {
        idle_on_ = true;
        idle_since_us_ = now;
        break;
      }
      if (now - idle_since_us_ < ms_to_us(num_.idle_ms)) break;
      idle_on_ = false;
      set_state(State::Drowsy, now);
      quiet_since_us_ = now;
      flush_asked_ = false;
      idle_sleeps_++;
      logf(log_, LogLevel::Info, "power: lying idle in REST for %u min: asleep as after A7 (light sleep in %u s)",
           (unsigned)(num_.idle_ms / 60000), (unsigned)(num_.after_ms / 1000));
      send_limp("lying idle");
      break;
    case State::Drowsy: {
      if (nothing_moves && posed_elsewhere()) {
        call_off("posed by a laptop", now);
        break;
      }
      // A7's LIMP: once the remote's stop and REST are done and nothing has moved for limp_ms,
      // whether or not a laptop is connected. Never from anything but REST: turned over in the
      // meantime, he may be lying on his side (the body's fall reflex laid him down), and a LIMP then
      // would leave him there: the sleep is called off instead.
      if (limp_pending_) {
        if (!nothing_moves) unmoved_since_us_ = now;
        else if (now - unmoved_since_us_ >= ms_to_us(num_.limp_ms)) {
          if (!a.lying_rest) {
            call_off("no longer lying in REST", now);
            break;
          }
          send_limp(a.maintenance ? "maintenance, lying still" : "A7, lying still");
        }
      }
      if (a.busy || host || a.host_clients > 0 || a.board_moving) {
        quiet_since_us_ = now;
        flush_asked_ = false;
        break;
      }
      if (now - quiet_since_us_ < ms_to_us(num_.after_ms)) break;
      // The card saver first: what it holds onto the card, the save waited for.
      if (saver_ != nullptr) {
        if (!flush_asked_) {
          saver_->save_now();  // as REC_SAVE: it starts at its next poll (the next pass)
          flush_asked_ = true;
          flush_at_us_ = now;
          flushes_++;
          break;
        }
        if (saver_->state() == KILO_RECORD_CARD_STATE_SAVING && now - flush_at_us_ < ms_to_us(num_.save_wait_ms)) break;
      }
      if (!limp_ && !a.lying_rest) {  // the LIMP was refused, and he has moved since: no LIMP now
        call_off("no longer lying in REST", now);
        break;
      }
      enter(now);
      break;
    }
    case State::Asleep:
      if (host || a.host_clients > 0) wake(State::Drowsy, "laptop", now);
      else if (a.busy || a.board_moving) wake(State::Drowsy, "busy", now);
      break;
  }
  network(now);
}

void Sleep::enter(uint64_t now) {
  uint64_t quiet = now - quiet_since_us_;
  set_state(State::Asleep, now);
  sleeps_++;
  flush_asked_ = false;
  // the servos are off since A7 as a rule; if not yet (or the LIMP was refused), now
  bool already = limp_;
  bool ok = already || send_limp("light sleep");
  const char* net = "none";
  if (hw_ != nullptr && hw_->net_device()) net = hw_->net_link() ? "kept on (a cable is in)" : "no link: PHY power-down";
  char q[24];
  duration(q, sizeof q, quiet);
  logf(log_, LogLevel::Info,
       "power: light sleep (%s after A7 with nothing else): servos off (LIMP%s), the loop idles %u ms a pass, "
       "Ethernet %s; battery %u mV",
       q, already ? " already" : ok ? "" : ": REFUSED by the link", (unsigned)num_.loop_ms, net,
       (unsigned)battery_.reading_mv());
}

void Sleep::wake(State to, const char* why, uint64_t now) {
  uint64_t slept = now - since_us_;
  set_state(to, now);
  quiet_since_us_ = now;  // Drowsy: the 30 s count from the wake
  flush_asked_ = false;
  wakes_++;
  format(last_wake_, sizeof last_wake_, "%s", why);
  if (net_ != Net::On) net_set(Net::On, now);
  char d[24], s[16];
  duration(d, sizeof d, slept);
  tenths(s, sizeof s, trend_.segments() != 0 ? trend_.segment(0).slope_x10 : BatteryTrend::kNoTrend);
  char again[64] = "";
  if (to == State::Drowsy)
    format(again, sizeof again, "; A7 still holds: asleep again after %u s of nothing",
           (unsigned)(num_.after_ms / 1000));
  logf(log_, LogLevel::Info, "power: awake (%s) after %s asleep; battery %u mV, %s mV/min while asleep%s", why, d,
       (unsigned)battery_.reading_mv(), s, again);
}

void Sleep::net_set(Net n, uint64_t now) {
  (void)now;
  bool save = n == Net::Save;
  if (save != (net_ == Net::Save) && hw_ != nullptr && !hw_->net_save(save)) {
    net_errors_++;
    logf(log_, LogLevel::Warn, "power: the Ethernet PHY did not take %s", save ? "its power-down" : "normal mode");
  }
  if (n == Net::Save && net_ == Net::On) {
    net_saves_++;
    logf(log_, LogLevel::Info, "power: no Ethernet link: PHY power-down (on by itself when a cable brings a signal; "
                               "a %u s look every %u s)",
         (unsigned)(num_.net_look_ms / 1000), (unsigned)(num_.net_every_ms / 1000));
  }
  if (n == Net::Look) net_looks_++;
  if (n == Net::On && net_ != Net::On && asleep())
    logf(log_, LogLevel::Info, "power: Ethernet link while asleep: PHY on");
  net_ = n;
}

void Sleep::network(uint64_t now) {
  net_device_ = hw_ != nullptr && hw_->net_device();
  if (!net_device_) return;
  if (state_ != State::Asleep) {
    if (net_ != Net::On) net_set(Net::On, now);
    return;
  }
  bool link = hw_->net_link();
  switch (net_) {
    case Net::On:
      if (!link) {
        net_set(Net::Save, now);
        net_next_us_ = now + ms_to_us(num_.net_every_ms);
      }
      return;
    case Net::Save:
      if (link) net_set(Net::On, now);
      else if (now >= net_next_us_) {  // a look starts every net_every_ms
        net_set(Net::Look, now);
        net_next_us_ += ms_to_us(num_.net_every_ms);
        if (net_next_us_ < now + ms_to_us(num_.net_look_ms)) net_next_us_ = now + ms_to_us(num_.net_every_ms);  // a long stall
      }
      return;
    case Net::Look:
      if (link) net_set(Net::On, now);
      else if (now + ms_to_us(num_.net_every_ms) >= net_next_us_ + ms_to_us(num_.net_look_ms)) net_set(Net::Save, now);  // its net_look_ms are up
      return;
  }
}

void Sleep::metric_line(uint32_t i, char* out, uint32_t n) const {
  uint64_t now = clock_.now_us();
  out[0] = '\0';
  switch (i) {
    case 0:
    {
      // servos: what the body says (TELEMETRY), whoever turned them off
      const BodyState& b = link_.state();
      const char* servos = "?";
      if (b.has_telemetry)
        servos = state::servos_off(b.telemetry)
                     ? "off"
                     : "on";
      format(out, n, "power: state=%s for_s=%u light_sleep=%s sleeps=%u wakes=%u last_wake=%s awake_s=%u "
                     "drowsy_s=%u asleep_s=%u servos=%s limps=%u idle_sleeps=%u",
             state_name(state_), (unsigned)((now - since_us_) / 1000000u), enabled_ ? "on" : "off", (unsigned)sleeps_,
             (unsigned)wakes_, last_wake_, (unsigned)(time_in_us(State::Awake) / 1000000u),
             (unsigned)(time_in_us(State::Drowsy) / 1000000u), (unsigned)(time_in_us(State::Asleep) / 1000000u), servos,
             (unsigned)limps_, (unsigned)idle_sleeps_);
      return;
    }
    case 1: {
      int32_t t = soc_.temp_mc;
      format(out, n, "power_hw: net=%s net_device=%s net_saves=%u net_looks=%u net_errors=%u card_flushes=%u "
                     "arm_mhz=%u temp_c=%d throttled=0x%x",
             net_name(net_), net_device_ ? "yes" : "no",
             (unsigned)net_saves_, (unsigned)net_looks_, (unsigned)net_errors_, (unsigned)flushes_,
             soc_ok_ ? (unsigned)(soc_.arm_hz / 1000000u) : 0u, soc_ok_ ? (int)(t / 1000) : 0,
             soc_ok_ ? (unsigned)soc_.throttled : 0u);
      return;
    }
    case 2: {
      char t1[16], t5[16], t15[16], t30[16], ts[16];
      tenths(t1, sizeof t1, trend_.trend(now, 60));
      tenths(t5, sizeof t5, trend_.trend(now, 300));
      tenths(t15, sizeof t15, trend_.trend(now, 900));
      tenths(t30, sizeof t30, trend_.trend(now, 1800));
      tenths(ts, sizeof ts, trend_.segment_trend());
      uint16_t rest = 0;
      battery_.rested_mv(&rest);
      format(out, n, "battery: mv=%u min_mv=%u mv_per_min_1m=%s 5m=%s 15m=%s 30m=%s this_state=%s samples=%u "
                     "rested_mv=%u",
             (unsigned)battery_.reading_mv(), (unsigned)battery_.min_mv(), t1, t5, t15, t30, ts,
             (unsigned)trend_.samples(), (unsigned)rest);
      return;
    }
    case 3: {
      size_t len = format(out, n, "power_segments:");
      if (trend_.segments() == 0) len += format(out + len, n - len, " none");
      for (uint32_t k = 0; k < trend_.segments(); k++) {
        const BatteryTrend::Segment& g = trend_.segment(k);
        char s[16];
        tenths(s, sizeof s, g.slope_x10);
        len += format(out + len, n - len, " %s:%us:%u-%umV:%s", state_name((State)g.state),
                      (unsigned)(g.end_s - g.start_s), (unsigned)g.first_mv, (unsigned)g.last_mv, s);
      }
      return;
    }
    default:
      return;
  }
}

}  // namespace power
}  // namespace kilo
