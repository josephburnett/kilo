// The eye signals (signal/signal.h): the eye
// language's patterns and its priorities (the guard's blue and red over
// everything but the reprogramming white; a one-shot waits for green and is
// dropped after kWaitUs; one waits behind the one playing), the SET_EYES it
// sends (a change again twice, so the body's echo window cannot lose it),
// and the Mind's call sites on a scripted body: ready after the first HELLO,
// a refused key, the C5 twice busy blink, light sleep dark.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "mind.h"
#include "signal/signal.h"
#include "tests/check.h"
#include "tests/mind_rig.h"

using namespace kilo;
using namespace kilo::signals;

namespace {

constexpr uint64_t kMs = 1000;
constexpr const auto& kEyes = kSpec.loops.eyes;
const State kCalm = {guard::Eyes::Green, false, false};

// The looks of one EyeLanguage from t0 to t1 (us), every 10 ms, with the same state.
std::vector<std::string> looks(EyeLanguage& e, const State& st, uint64_t t0, uint64_t t1) {
  std::vector<std::string> out;
  for (uint64_t t = t0; t < t1; t += 10 * kMs) {
    const char* n = look_name(e.look(st, t));
    if (out.empty() || out.back() != n) out.push_back(n);
  }
  return out;
}

void test_names_and_sounds() {
  CHECK(std::strcmp(signal_sound(Signal::Ready), "mew") == 0 && std::strcmp(signal_sound(Signal::Done), "trill") == 0);
  CHECK(std::strcmp(signal_sound(Signal::Refused), "hiss") == 0 && std::strcmp(signal_sound(Signal::Failed), "hiss") == 0);
  CHECK(std::strcmp(signal_sound(Signal::GaveUp), "meow") == 0 && std::strcmp(signal_sound(Signal::GuardRed), "hiss") == 0);
  CHECK(signal_sound(Signal::Flashing) == nullptr && std::strcmp(signal_sound(Signal::RefusedBattery), "hiss") == 0);
  CHECK(std::strcmp(signal_name(Signal::GaveUp), "gave_up") == 0);
  // the colours: the guard's own levels, every one distinct
  const Look all[] = {kOff, kGreen, kBlue, kRed, kOrange, kWhite, kPurple, kDimGreen, kDimCyan, kYellow};
  for (const Look& a : all)
    for (const Look& b : all) CHECK(&a == &b || !same(a, b));
  CHECK(kGreen.g == 3 && kOrange.g == 1 && kWhite.mask == 0x3F);
}

void test_patterns() {
  {  // not ready yet: dark, whatever the guard, busy or sleep say; then ready: steady green, for good
    EyeLanguage e{kEyes};
    CHECK(!e.ready() && looks(e, kCalm, 0, 3000 * kMs) == std::vector<std::string>({"off"}));
    CHECK(same(e.look({guard::Eyes::Red, false, true}, 3000 * kMs), kOff) &&
          same(e.look({guard::Eyes::Blue, true, false}, 3000 * kMs), kOff));
    e.show(Signal::Ready, 3000 * kMs);
    CHECK(e.ready() && !e.playing() && e.shown() == 0);  // no flashes: dark -> green is the signal
    CHECK(looks(e, kCalm, 3000 * kMs, 6000 * kMs) == std::vector<std::string>({"green"}));
    e.show(Signal::Ready, 6000 * kMs);  // again (awake after light sleep): nothing changes
    CHECK(looks(e, kCalm, 6000 * kMs, 7000 * kMs) == std::vector<std::string>({"green"}));
  }
  {  // the steady states
    EyeLanguage e{kEyes};
    e.show(Signal::Ready, 0);
    CHECK(looks(e, kCalm, 0, 3000 * kMs) == std::vector<std::string>({"green"}));
    CHECK(looks(e, {guard::Eyes::Orange, false, false}, 0, 1000 * kMs) == std::vector<std::string>({"orange"}));
    // the exploring mode: yellow where green would show, and nothing else gives way to it
    const auto exploring = [](guard::Eyes g, bool asleep = false, bool busy = false, bool maintenance = false, bool limp = false) {
      return State{g, asleep, busy, maintenance, limp, true};
    };
    CHECK(looks(e, exploring(guard::Eyes::Green), 0, 1000 * kMs) == std::vector<std::string>({"yellow"}));
    CHECK(looks(e, exploring(guard::Eyes::Orange), 0, 1000 * kMs) == std::vector<std::string>({"orange"}));
    CHECK(looks(e, exploring(guard::Eyes::Blue), 0, 1000 * kMs) == std::vector<std::string>({"blue"}));
    CHECK(looks(e, exploring(guard::Eyes::Red), 0, 1000 * kMs) == std::vector<std::string>({"red"}));
    CHECK(looks(e, exploring(guard::Eyes::Green, false, true), 0, 1000 * kMs) == std::vector<std::string>({"white", "off"}));
    CHECK(looks(e, exploring(guard::Eyes::Green, false, false, true, true), 0, 1000 * kMs) == std::vector<std::string>({"dim cyan"}));
    // busy: white half a second, dark half a second
    std::vector<std::string> busy = looks(e, {guard::Eyes::Green, false, true}, 0, 2000 * kMs);
    CHECK(busy == std::vector<std::string>({"white", "off", "white", "off"}));
    CHECK(same(e.look({guard::Eyes::Green, false, true}, 499 * kMs), kWhite) &&
          same(e.look({guard::Eyes::Green, false, true}, 500 * kMs), kOff));
    // asleep: dark, a 100 ms dim green blink every 5 s
    State asleep = {guard::Eyes::Green, true, true};  // (asleep wins over busy)
    int blink_ms = 0;
    for (uint64_t t = 0; t < 10000 * kMs; t += kMs) blink_ms += same(e.look(asleep, t), kDimGreen) ? 1 : 0;
    CHECK(blink_ms == 200 && same(e.look(asleep, 2000 * kMs), kOff));
  }
  {  // maintenance, limp: steady dim cyan whatever the guard, sleep or busy say; a refused key's flash shows over it at
     // once. The servos still on: blinking
    EyeLanguage e{kEyes};
    e.show(Signal::Ready, 0);
    const State st = {guard::Eyes::Red, true, true, true, true};
    CHECK(looks(e, {guard::Eyes::Red, true, true, true, false}, 0, 2000 * kMs) ==
          std::vector<std::string>({look_name(kDimCyan), "off", look_name(kDimCyan), "off"}));
    CHECK(looks(e, st, 0, 6000 * kMs) == std::vector<std::string>({look_name(kDimCyan)}));
    e.show(Signal::Refused, 6000 * kMs);
    CHECK(same(e.look(st, 6000 * kMs), kPurple) && same(e.look(st, 7000 * kMs), kDimCyan));
  }
  {  // three quick flashes, then the state again
    struct C {
      Signal s;
      const char* colour;
    };
    const C cases[] = {{Signal::Done, "green"}, {Signal::Refused, "purple"}, {Signal::RefusedBattery, "orange"},
                       {Signal::Failed, "red"}, {Signal::GaveUp, "red"}};
    for (const C& c : cases) {
      EyeLanguage e{kEyes};
      e.show(Signal::Ready, 0);
      e.show(c.s, 1000 * kMs);
      std::vector<std::string> l = looks(e, kCalm, 1000 * kMs, 3000 * kMs);
      std::vector<std::string> want = {c.colour, "off", c.colour, "off", c.colour, "off", "green"};
      CHECKF(l == want, "%s: %zu looks", signal_name(c.s), l.size());
      CHECK(e.shown() == 1 && e.dropped() == 0);
      CHECK(e.length() == 900 * kMs);
    }
  }
  {  // a one-shot over busy and over sleep, which come back after it
    EyeLanguage e{kEyes};
    e.show(Signal::Ready, 0);
    e.show(Signal::Done, 0);
    std::vector<std::string> l = looks(e, {guard::Eyes::Green, false, true}, 0, 1500 * kMs);
    CHECK(l.size() >= 7 && l[0] == "green" && l[5] == "off" && l[6] == "white");
  }
}

void test_priorities() {
  const State blue = {guard::Eyes::Blue, false, false}, red = {guard::Eyes::Red, false, true};
  {  // the guard's blue and red win over busy, and over a flash already playing
    EyeLanguage e{kEyes};
    e.show(Signal::Ready, 0);
    CHECK(same(e.look(red, 0), kRed) && same(e.look(blue, 600 * kMs), kBlue));
    e.show(Signal::Refused, 1000 * kMs);
    CHECK(same(e.look(kCalm, 1000 * kMs), kPurple));
    CHECK(same(e.look(blue, 1050 * kMs), kBlue));  // a hand in his face mid-flash: blue
    CHECK(same(e.look(kCalm, 1350 * kMs), kPurple));  // gone: the flash goes on where its time is
  }
  {  // a one-shot asked while blue waits for green ...
    EyeLanguage e{kEyes};
    e.show(Signal::Ready, 0);
    e.show(Signal::Done, 0);
    for (uint64_t t = 0; t < 2000 * kMs; t += 10 * kMs) CHECK(same(e.look(blue, t), kBlue));
    CHECK(!e.playing() && e.shown() == 0);
    CHECK(same(e.look(kCalm, 2000 * kMs), kGreen) && e.playing());  // ... and then plays whole
    CHECK(looks(e, kCalm, 2000 * kMs, 4000 * kMs) == std::vector<std::string>({"green", "off", "green", "off", "green", "off", "green"}));
  }
  {  // ... but at most kWaitUs: then it is dropped, not shown late
    EyeLanguage e{kEyes};
    e.show(Signal::Ready, 0);
    e.show(Signal::Failed, 0);
    for (uint64_t t = 0; t <= kEyes.wait_ms * kMs + 10 * kMs; t += 10 * kMs) e.look(blue, t);
    CHECK(e.dropped() == 1 && !e.playing());
    CHECK(looks(e, kCalm, 3100 * kMs, 5000 * kMs) == std::vector<std::string>({"green"}));
  }
  {  // one waits behind the playing one; a third replaces the waiting one
    EyeLanguage e{kEyes};
    e.show(Signal::Ready, 0);
    e.show(Signal::Done, 0);
    e.look(kCalm, 0);
    e.show(Signal::Refused, 100 * kMs);
    e.show(Signal::Failed, 200 * kMs);  // replaces Refused
    std::vector<std::string> l = looks(e, kCalm, 0, 3000 * kMs);
    std::vector<std::string> want = {"green", "off", "green", "off", "green", "off", "red", "off",
                                     "red",   "off", "red",   "off", "green"};
    CHECKF(l == want, "%zu looks", l.size());
    CHECK(e.shown() == 2 && e.dropped() == 1);
  }
  {  // the reprogramming white over everything, until ready (it worked) ...
    EyeLanguage e{kEyes};
    e.show(Signal::Flashing, 0);
    CHECK(e.flashing() && same(e.look(red, 0), kWhite) && same(e.look(kCalm, 20000 * kMs), kWhite));
    e.show(Signal::Ready, 20000 * kMs);
    CHECK(!e.flashing() && looks(e, kCalm, 20000 * kMs, 22000 * kMs) == std::vector<std::string>({"green"}));
  }
  {  // ... or the failure's red flashes, before ready (at once: the guard is not shown yet), then dark
    EyeLanguage e{kEyes};
    e.show(Signal::Flashing, 0);
    e.show(Signal::Failed, 20000 * kMs);
    CHECK(!e.flashing() && looks(e, blue, 20000 * kMs, 22000 * kMs) ==
                               std::vector<std::string>({"red", "off", "red", "off", "red", "off"}));
    e.show(Signal::Ready, 22000 * kMs);  // the body answers: he is usable
    CHECK(same(e.look(kCalm, 22000 * kMs), kGreen));
  }
  {  // a refused card flash before ready: purple x3, then dark until ready
    EyeLanguage e{kEyes};
    CHECK(same(e.look(kCalm, 0), kOff));
    e.show(Signal::Refused, 1000 * kMs);
    CHECK(looks(e, kCalm, 1000 * kMs, 3000 * kMs) ==
          std::vector<std::string>({"purple", "off", "purple", "off", "purple", "off"}));
  }
  {  // the guard's hiss: a sound only, the eyes are the guard's red already
    EyeLanguage e{kEyes};
    e.show(Signal::Ready, 0);
    e.show(Signal::GuardRed, 0);
    CHECK(!e.playing() && same(e.look(kCalm, 10 * kMs), kGreen) && e.shown() == 0);
  }
}

// ---- the SET_EYES it sends ----------------------------------------------------------------------------

struct LinkRig {
  FakeBody body;
  CaptureLog log;
  SerialLink link{body.serial, body.clock, log};
  EyeDriver driver{link, kEyes};
  LinkRig() {
    body.eyes = true;
    link.connect();
    for (int i = 0; i < 50; i++) pass(kCalmLook());
  }
  static Look kCalmLook() { return kGreen; }
  void pass(const Look& l) {
    link.mark_alive();
    body.step();
    link.poll();
    driver.poll(l, true, body.clock.now_us());
    link.poll();
    body.react();
  }
};

void test_driver_repeats_a_change() {
  LinkRig r;
  size_t before = r.body.count(KILO_MSG_SET_EYES);
  CHECK(before >= 1 && same(r.driver.sent(), kGreen));
  uint64_t t0 = r.body.clock.now_us();
  for (int i = 0; i < 25; i++) r.pass(kPurple);  // 100 ms
  std::vector<Sent> s = r.body.of(KILO_MSG_SET_EYES);
  int purple = 0;
  for (size_t i = before; i < s.size(); i++)
    if (s[i].payload.size() == 4 && s[i].payload[1] == kEyes.level && s[i].payload[3] == kEyes.level) purple++;
  // the change and its two repeats (40 and 80 ms later), whatever the 5 Hz refresh adds
  CHECKF(purple >= 3 && purple <= 4, "%d purple SET_EYES in %u ms", purple,
         (unsigned)((r.body.clock.now_us() - t0) / 1000));
  CHECK(r.driver.changes() == 2);
  // the same look for 1 s: only the refresh (5 Hz)
  size_t mid = r.body.count(KILO_MSG_SET_EYES);
  for (int i = 0; i < 250; i++) r.pass(kPurple);
  size_t refreshes = r.body.count(KILO_MSG_SET_EYES) - mid;
  CHECKF(refreshes >= 4 && refreshes <= 6, "%zu SET_EYES in 1 s of the same look", refreshes);
  // not driven (old firmware): nothing more
  size_t off = r.body.count(KILO_MSG_SET_EYES);
  r.link.clear_goal(KILO_MSG_SET_EYES);
  for (int i = 0; i < 50; i++) {
    r.link.mark_alive();
    r.body.step();
    r.link.poll();
    r.driver.poll(kRed, false, r.body.clock.now_us());
    r.body.react();
  }
  CHECK(r.body.count(KILO_MSG_SET_EYES) == off);
}

// ---- the Mind's call sites ----------------------------------------------------------------------------

struct EyeRig : MindRig {
  explicit EyeRig(const MindConfig& c) : MindRig(c) { body.eyes = true; }
  // The SET_EYES colours sent since index from, as names, consecutive repeats folded.
  std::vector<std::string> sent_looks(size_t from) const {
    std::vector<std::string> out;
    std::vector<Sent> s = body.of(KILO_MSG_SET_EYES);
    for (size_t i = from; i < s.size(); i++) {
      if (s[i].payload.size() != 4) continue;
      auto thirds = [&](int k) { return (uint8_t)(s[i].payload[k] * 3 / kEyes.level); };  // (as look() has them)
      Look l = {s[i].payload[0], thirds(1), thirds(2), thirds(3)};
      const char* n = look_name(l);
      if (out.empty() || out.back() != n) out.push_back(n);
    }
    return out;
  }
  const char* now() const { return look_name(mind.eye_driver().sent()); }
};

void test_mind_ready_and_refused_key() {
  MindConfig c = MindRig::remote_cfg();
  c.battery_moves = MindRig::kFreshPack;
  EyeRig r(c);
  r.body.batt_mv = 7300;  // under the rear-up's 7400 mV (no play on this pack): tired too (the eyes orange)
  r.start(1500);
  std::vector<std::string> l = r.sent_looks(0);
  // dark until ready (the HELLO, then TELEMETRY), then steady orange (tired: power/battery.h tired): no flashes
  CHECKF(l.back() == "orange" && (l.size() == 1 || (l.size() == 2 && l[0] == "off")),
         "%zu looks after the first HELLO (first %s)", l.size(), l.empty() ? "-" : l[0].c_str());
  CHECK(r.signals(signals::Signal::Ready) == 1 && r.mind.ready() && r.mind.eyes().shown() == 0 && r.mind.tired());
  // a key refused for the battery (A1's rear-up on a low battery): three quick orange flashes, dark between,
  // then the steady orange again
  size_t from = r.body.count(KILO_MSG_SET_EYES);
  r.key(0x42, 4000);
  l = r.sent_looks(from);
  while (!l.empty() && l[0] == "orange" && l.size() > 7) l.erase(l.begin());  // the steady orange's own repeats
  CHECKF(l.size() == 7 && l[0] == "orange" && l[1] == "off" && l[2] == "orange" && l[3] == "off" &&
             l[4] == "orange" && l[5] == "off" && l[6] == "orange",
         "%zu looks after a key refused for the battery (first %s)", l.size(), l.empty() ? "-" : l[0].c_str());
  CHECK(r.signals(signals::Signal::RefusedBattery) == 1 && r.signals(signals::Signal::Refused) == 0);
  // refused for anything else (on USB power): three purple flashes
  r.body.batt_mv = 0;
  r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
  r.run_ms(500);
  from = r.body.count(KILO_MSG_SET_EYES);
  r.key(0x42, 1500);
  l = r.sent_looks(from);
  while (!l.empty() && l[0] == "green") l.erase(l.begin());
  CHECKF(l.size() == 7 && l[0] == "purple" && l[1] == "off" && l[2] == "purple" && l[4] == "purple" && l[6] == "green",
         "%zu looks after a refused key (first %s)", l.size(), l.empty() ? "-" : l[0].c_str());
  CHECK(r.signals(signals::Signal::Refused) == 1);
}

// C7: his eyes are yellow while the exploring mode is on and green again when another key has ended it; a key refused
// meanwhile still flashes purple over it.
void test_mind_exploring_is_yellow() {
  MindConfig c = MindRig::remote_cfg();
  c.battery_moves = MindRig::kFreshPack;
  EyeRig r(c);
  r.start(1500);
  CHECK(r.sent_looks(0).back() == "green");
  size_t from = r.body.count(KILO_MSG_SET_EYES);
  r.key(0xE2);  // C7
  r.run_ms(1500);
  CHECK(r.mind.exploring());
  std::vector<std::string> l = r.sent_looks(from);
  CHECKF(!l.empty() && l.back() == "yellow", "%zu looks, the last %s", l.size(), l.empty() ? "-" : l.back().c_str());
  from = r.body.count(KILO_MSG_SET_EYES);
  r.key(0x02);  // B6
  r.run_ms(1500);
  l = r.sent_looks(from);
  CHECKF(!r.mind.exploring() && !l.empty() && l.back() == "green", "exploring %d, the last look %s", (int)r.mind.exploring(), l.empty() ? "-" : l.back().c_str());
}

void test_mind_ready_waits_for_the_card_check() {
  // the boot-time card flash check holds ready: dark (the body alive, the guard green) until it is over
  EyeRig r(MindRig::remote_cfg());
  r.mind.hold_ready(true);
  r.start(3000);
  std::vector<std::string> l = r.sent_looks(0);
  CHECKF(l == std::vector<std::string>({"off"}) && !r.mind.ready(), "%zu looks while held (first %s)", l.size(),
         l.empty() ? "-" : l[0].c_str());
  CHECK(r.signals(signals::Signal::Ready) == 0);
  r.mind.hold_ready(false);
  r.run_ms(200);
  CHECK(r.mind.ready() && std::strcmp(r.now(), "green") == 0 && r.signals(signals::Signal::Ready) == 1);
  CHECK(r.sent_looks(0) == std::vector<std::string>({"off", "green"}));
}

void test_mind_measure_busy() {
  EyeRig r(MindRig::remote_cfg());
  r.start(1500);
  r.key(0x90, 1500);  // C5: the calibration posture
  size_t from = r.body.count(KILO_MSG_SET_EYES);
  r.key(0x90, 3000);  // C5 again: stand, wait for him to be still, measure: busy
  std::vector<std::string> l = r.sent_looks(from);
  int whites = 0;
  for (const std::string& s : l) whites += s == "white" ? 1 : 0;
  CHECKF(whites >= 2 && l.size() >= 4, "%d white blinks in 3 s", whites);
  CHECK(r.mind.remote().measure_pending() || r.mind.measure().active());
  // any key stops it (STOPPED: no flash), the eyes green again
  r.key(0x02, 3000);  // (the routine's end waits up to 1.5 s for the body)
  CHECKF(!r.mind.measure().active() && !r.mind.remote().measure_pending() && std::strcmp(r.now(), "green") == 0,
         "measure %d pending %d eyes %s", r.mind.measure().active(), r.mind.remote().measure_pending(), r.now());
  CHECK(r.signals(signals::Signal::Failed) == 0);
}

void test_mind_measure_stops_itself() {
  // he stops by himself (tipped past 25 degrees): three red flashes
  EyeRig r(MindRig::remote_cfg());
  r.start(1500);
  r.key(0x90, 1500);
  r.key(0x90, 3000);
  CHECK(r.mind.measure().active());
  size_t at = r.body.count(KILO_MSG_SET_EYES);
  r.body.pitch = 30 * 16;
  r.run_ms(3000);
  r.body.pitch = 0;
  CHECK(!r.mind.measure().active() && r.signals(signals::Signal::Failed) == 1);
  std::vector<std::string> l = r.sent_looks(at);
  int reds = 0;
  for (const std::string& s : l) reds += s == "red" ? 1 : 0;
  CHECKF(reds == 3, "%d red flashes after the routine stopped itself", reds);
}

void test_mind_light_sleep_dark() {
  MindConfig c = MindRig::remote_cfg();
  c.light_sleep = true;
  EyeRig r(c);
  r.start(1500);
  r.key(0xA2, 40000);  // A7: rest, the servos off, 30 s later asleep
  CHECK(r.mind.sleep().asleep());
  size_t from = r.body.count(KILO_MSG_SET_EYES);
  r.run_ms(10000);
  std::vector<std::string> l = r.sent_looks(from);
  int blinks = 0, other = 0;
  for (const std::string& s : l) {
    if (s == "dim green") blinks++;
    else if (s != "off") other++;
  }
  CHECKF(blinks == 2 && other == 0, "asleep 10 s: %d blinks, %d other looks", blinks, other);
  r.key(0x02, 1500);  // B6 wakes him: green again (the mew; no flashes)
  CHECK(!r.mind.sleep().asleep() && r.signals(signals::Signal::Ready) == 2 && std::strcmp(r.now(), "green") == 0);
  CHECK(r.mind.eyes().shown() == 0);
}

}  // namespace

int main() {
  test_names_and_sounds();
  test_patterns();
  test_priorities();
  test_driver_repeats_a_change();
  test_mind_ready_and_refused_key();
  test_mind_exploring_is_yellow();
  test_mind_ready_waits_for_the_card_check();
  test_mind_measure_busy();
  test_mind_measure_stops_itself();
  test_mind_light_sleep_dark();
  return report("signal");
}
