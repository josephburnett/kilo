// The reader of recordings (record/reader.h) on what the recorder's own store wrote (record/flight.h): the
// records and frames as they went in, a struct older or newer than this one, protocol 2's frames, a recording
// from before the typed records, a saved log, named streams, plays, damage, and the repository's picture filter
// (record/pictures.h) there and back.
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include "record/flight.h"
#include "record/old_text.h"
#include "record/pictures.h"
#include "record/plays.h"
#include "record/reader.h"
#include "tests/check.h"

using namespace kilo;
using namespace kilo::recording;
using record::FlightStore;

namespace {

constexpr int64_t kT0 = 5000000;

// Blocks as the recorder writes them.
struct Tape {
  std::vector<uint8_t> mem = std::vector<uint8_t>(16 * record::kBlockBytes);
  FlightStore f;
  explicit Tape(uint16_t format = 0, uint16_t body = 0, uint32_t boot = 7) {  // 0: a mind from before START
    const kilo_rec_start_t s = {1000000, 0, format, body};
    f.attach(mem.data(), (uint32_t)mem.size(), format != 0 ? &s : nullptr);
    f.set_boot(boot);
  }
  void put(uint8_t kind, int64_t t, const std::string& s) { CHECK(f.append(kind, (uint64_t)t, s.data(), (uint32_t)s.size())); }
  template <class T>
  void typed(uint8_t kind, int64_t t, const T& v, const std::string& texts = "", size_t size = sizeof(T)) {
    put(kind, t, std::string((const char*)&v, size) + texts);
  }
  template <class T>
  void frame(int64_t t, uint8_t msg, const T& v, size_t size = sizeof(T), uint8_t kind = KILO_WALK_RECORD_RX) {
    put(kind, t, std::string({(char)msg, (char)9}) + std::string((const char*)&v, size));
  }
  void log(int64_t t, const std::string& s) { put(KILO_WALK_RECORD_LOG, t, "\1" + s); }
  void mark(int64_t t, const std::string& s) { put(KILO_WALK_RECORD_MARK, t, s); }
  std::vector<uint8_t> bytes() const {
    std::vector<uint8_t> out;
    for (uint32_t s = f.first_seq(); s <= f.last_seq(); s++) out.insert(out.end(), f.block(s), f.block(s) + f.used(s));
    return out;
  }
};
bool open(const std::vector<uint8_t>& b, Recording* r) { return r->open(b.data(), b.size()); }

kilo_telemetry_t telemetry(uint16_t tick, double pitch) {
  kilo_telemetry_t t{};
  t.tick = tick;
  t.pitch = (int16_t)(pitch * 16);
  t.batt_mv = 7900;
  return t;
}

void test_what_went_in_comes_out() {
  Tape w;
  kilo_rec_key_t key{};
  key.outcome = KILO_KEY_OUTCOME_REFUSED;
  w.typed(KILO_WALK_RECORD_KEY, kT0, key, std::string("A1\0rear up\0too low", 18));
  for (int i = 0; i < 3000; i++) w.frame(kT0 + i * 20000, KILO_MSG_TELEMETRY, telemetry((uint16_t)i, i * 0.01));
  Recording r;
  CHECK(open(w.bytes(), &r));
  CHECK(r.blocks().size() == w.f.blocks() && r.blocks().size() > 2 && r.blocks()[0].boot == 7);
  CHECK(r.typed() && r.bad_records() == 0 && r.garbage() == 0 && r.items().size() == 3001);
  CHECK(r.first_us() == kT0 && r.last_us() == kT0 + 2999 * 20000);
  const auto tel = r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
  CHECK(tel.size() == 3000 && tel[2999].v.tick == 2999 && tel[2999].item->seq == 9 && tel[2999].t_us == r.last_us());
  const auto keys = r.of<kilo_rec_key_t>(KILO_WALK_RECORD_KEY);
  CHECK(keys.size() == 1 && keys[0].v.outcome == KILO_KEY_OUTCOME_REFUSED);
  CHECK(r.text(*keys[0].item, 0) == "A1" && r.text(*keys[0].item, 1) == "rear up" && r.text(*keys[0].item, 2) == "too low");
  CHECK(r.text(*keys[0].item, 3).empty());
}

void test_older_and_newer_structs() {
  Tape w;
  kilo_telemetry_t t = telemetry(1, 5);
  w.frame(kT0, KILO_MSG_TELEMETRY, t, offsetof(kilo_telemetry_t, batt_mv));  // before the fields from there on
  struct {
    kilo_telemetry_t t;
    uint8_t more[3];
  } __attribute__((packed)) newer{t, {1, 2, 3}};
  w.frame(kT0 + 1, KILO_MSG_TELEMETRY, newer);
  // protocol 2: the leg targets under POSE's number, told by their size
  kilo_old_feet_t feet{};
  feet.tick = 345;
  w.frame(kT0 + 2, KILO_MSG_POSE, feet, sizeof feet, KILO_WALK_RECORD_TX);
  kilo_pose_t pose{};
  pose.tick = 678;
  w.frame(kT0 + 3, KILO_MSG_POSE, pose, sizeof pose, KILO_WALK_RECORD_TX);
  Recording r;
  CHECK(open(w.bytes(), &r));
  const auto tel = r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
  CHECK(tel.size() == 2 && tel[0].v.pitch == 80 && tel[0].v.batt_mv == 0 && tel[1].v.batt_mv == 7900);
  const auto old = r.of<kilo_old_feet_t>(KILO_WALK_RECORD_TX, KILO_MSG_POSE, true);
  const auto now = r.of<kilo_pose_t>(KILO_WALK_RECORD_TX, KILO_MSG_POSE);
  CHECK(old.size() == 1 && old[0].v.tick == 345 && now.size() == 1 && now[0].v.tick == 678);
  CHECK(layout_of(KILO_WALK_RECORD_TX, KILO_MSG_POSE, true) != layout_of(KILO_WALK_RECORD_TX, KILO_MSG_POSE));
}

void test_streams_by_name() {
  Tape w;
  w.frame(kT0, KILO_MSG_TELEMETRY, telemetry(1, -12.5));
  kilo_rec_watch_t watch{};
  watch.ahead_roll = -40;
  w.typed(KILO_WALK_RECORD_WATCH, kT0 + 5, watch);
  Recording r;
  CHECK(open(w.bytes(), &r));
  Column c;
  CHECK(find_column("PITCH", &c) && c.layout->msg == KILO_MSG_TELEMETRY && value_of(r, r.items()[0], c) == -12.5);
  CHECK(find_column("WATCH.ahead_roll", &c) && value_of(r, r.items()[1], c) == -2.5);
  CHECK(find_column("JOINTS.angle[3]", &c) && c.index == 3);
  CHECK(!find_column("NO_SUCH", &c) && !find_column("WATCH.no_such", &c) && !find_column("JOINTS.angle[99]", &c));
}

void test_before_the_typed_records() {
  Tape w;
  w.log(kT0, "remote A1 (0x45, rear up): trick rear_up started");
  w.put(KILO_WALK_RECORD_RUN, kT0 + 1000, [] {
    kilo_run_mark_t m{};
    m.id = 3, m.kind = KILO_RUN_KIND_TRICK, m.event = KILO_RUN_EVENT_BEGIN;
    return std::string((const char*)&m, sizeof m);
  }());
  w.mark(kT0 + 1000, "trick id=3 trick=rear_up speed=64 mirror=0 battery_mv=7900 mode=IDLE by=remote");
  w.mark(kT0 + 9000, "play speed=64");
  w.mark(kT0 + 900000, "end reason=FELL elapsed_ms=891 expected_ticks=90 battery_mv=7800 why=the body fell over");
  w.mark(kT0 + 900000, "watch off_balance=1 refused=0 worst=229 at_ms=700 frame=7 roll=-224 model_roll=5 nose_up=0 model_nose_up=0");
  Recording r;
  CHECK(open(w.bytes(), &r));
  CHECK(!r.typed());
  const auto keys = r.of<kilo_rec_key_t>(KILO_WALK_RECORD_KEY);
  CHECK(keys.size() == 1 && (keys[0].item->flags & Item::kMade) && r.text(*keys[0].item, 0) == "A1");
  const std::vector<Play> ps = plays(r);
  CHECK(ps.size() == 1);
  if (ps.size() != 1) return;
  const Play& p = ps[0];
  CHECK(p.made && p.trick == "rear_up" && p.run == 3 && p.play_us == kT0 + 9000 && p.end_us == kT0 + 900000);
  CHECK(p.reason == "FELL" && p.why == "the body fell over" && p.elapsed_ms == 891 && p.battery_mv == 7900);
  CHECK(p.has_verdict && p.verdict.worst == 366 && p.verdict.worst_frame == 7 && p.verdict.reached == -1);
  CHECK(!p.verdict.loaded);

  // the same sentences in a recording with one typed record of its own are left alone
  kilo_rec_loop_t loop{};
  w.typed(KILO_WALK_RECORD_LOOP, kT0 + 1000000, loop);
  Recording t;
  CHECK(open(w.bytes(), &t));
  CHECK(t.typed() && t.of<kilo_rec_key_t>(KILO_WALK_RECORD_KEY).empty());
}

// A recording that says its format reads no sentence and no MARK: words that contradict its records change nothing.
void test_facts_come_from_records() {
  Tape w(KILO_HOST_WALK_FORMAT);
  kilo_run_mark_t m{};
  m.id = 3, m.kind = KILO_RUN_KIND_TRICK, m.event = KILO_RUN_EVENT_BEGIN;
  w.typed(KILO_WALK_RECORD_RUN, kT0, m);
  kilo_rec_play_begin_t b{};
  b.run = 3, b.speed = 64;
  w.typed(KILO_WALK_RECORD_PLAY_BEGIN, kT0, b, std::string("hi", 2));
  w.mark(kT0 + 2000, "play speed=32 tick=7");
  kilo_rec_play_start_t s{};
  s.run = 3, s.tick = 500, s.speed = 64;
  w.typed(KILO_WALK_RECORD_PLAY_START, kT0 + 9000, s);
  w.log(kT0 + 10000, "remote A1 (0x45, rear up): trick rear_up started");
  w.log(kT0 + 11000, "power: light sleep");
  w.mark(kT0 + 12000, "end reason=FELL why=words");
  kilo_telemetry_t t = telemetry(520, 1);
  w.frame(kT0 + 40000, KILO_MSG_TELEMETRY, t);
  kilo_rec_expected_t e{};
  e.tick = 520, e.move = KILO_WATCH_MOVE_PLAY, e.flags = KILO_EXPECTED_FLAGS_PITCH;
  w.typed(KILO_WALK_RECORD_EXPECTED, kT0 + 40001, e);
  w.typed(KILO_WALK_RECORD_PATH, kT0 + 9000, kilo_rec_path_t{});
  for (const uint16_t tick : {(uint16_t)520, (uint16_t)999}) {  // the second names a reading that is not there
    kilo_rec_residual_t d{};
    d.tick = tick, d.pitch = -40, d.grown_pitch = 120;
    w.typed(KILO_WALK_RECORD_RESIDUAL, kT0 + 40002, d);
  }
  for (const uint16_t tick : {(uint16_t)520, (uint16_t)999}) {
    kilo_rec_verdict_t v{};
    v.run = 3, v.has_worst = 1, v.worst = -40, v.worst_axis = 1, v.worst_tick = tick;
    w.typed(KILO_WALK_RECORD_VERDICT, kT0 + 50000, v, std::string("hi", 2));
  }
  kilo_rec_play_end_t end{};
  end.run = 3, end.reason = KILO_PLAY_END_DONE;
  w.typed(KILO_WALK_RECORD_PLAY_END, kT0 + 60000, end, std::string("hi", 2));
  Recording r;
  CHECK(open(w.bytes(), &r));
  CHECK(r.facts() && r.of<kilo_rec_key_t>(KILO_WALK_RECORD_KEY).empty() && sleeps(r).empty());
  const auto ps = plays(r);
  CHECK(ps.size() == 1);
  if (ps.size() != 1) return;
  CHECK(!ps[0].made && ps[0].play_us == kT0 + 9000 && ps[0].base_tick == 500 && ps[0].speed == 64 && ps[0].reason == "DONE");
  CHECK(ps[0].has_verdict && ps[0].verdict.has_worst && !ps[0].verdict.found);  // (the last one's: said, not made up)
  int lost = -1;
  const auto x = watched(r, INT64_MIN, INT64_MAX, &lost);
  CHECK(x.size() == 1 && lost == 1 && x[0].off[1] == -40 && x[0].grown[1] == 120);
}

// Formats 9 to 12: the records each brought, and beside them the words that were the only place for some facts. No
// START, so the format is not said, and the words are read: whichever kinds the recording holds.
void test_the_formats_before_start() {
  for (int format = 9; format <= 12; format++) {
    Tape w;
    w.frame(kT0, KILO_MSG_TELEMETRY, telemetry(520, 1));
    w.typed(KILO_WALK_RECORD_FRAME, kT0 + 1, kilo_rec_frame_t{});  // 9
    if (format >= 10) {
      kilo_rec_expected_t e{};
      e.tick = 520, e.move = KILO_WATCH_MOVE_PLAY, e.flags = KILO_EXPECTED_FLAGS_PITCH;
      w.typed(KILO_WALK_RECORD_EXPECTED, kT0 + 2, e);
      kilo_rec_residual_t d{};
      d.tick = 520, d.pitch = -40;
      w.typed(KILO_WALK_RECORD_RESIDUAL, kT0 + 3, d);
    }
    if (format >= 11) w.typed(KILO_WALK_RECORD_MOTION, kT0 + 4, kilo_rec_motion_t{});
    if (format >= 12) w.typed(KILO_WALK_RECORD_PATH, kT0 + 5, kilo_rec_path_t{});
    w.mark(kT0 + 6, "sound name=meow volume=50 ms=700");
    w.log(kT0 + 1000, "remote A1 (0x45, rear up): trick rear_up started");
    w.log(kT0 + 2000, "asked for a reboot");
    Recording r;
    CHECK(open(w.bytes(), &r));
    CHECKF(r.typed() && r.format() == 0 && !r.facts() && r.bad_records() == 0, "format %d", format);
    const auto sounds = r.of<kilo_rec_sound_t>(KILO_WALK_RECORD_SOUND);
    CHECKF(sounds.size() == 1 && r.text(*sounds[0].item, 0) == "meow" && (sounds[0].item->flags & Item::kMade), "format %d", format);
    CHECKF(r.of<kilo_rec_restart_t>(KILO_WALK_RECORD_RESTART).size() == 1, "format %d", format);
    CHECKF(r.of<kilo_rec_key_t>(KILO_WALK_RECORD_KEY).empty(), "format %d", format);  // (KEY is older: its words are left alone)
    const auto x = watched(r);
    CHECKF(x.size() == (format >= 10 ? 1u : 0u) && (x.empty() || x[0].off[1] == -40), "format %d: %zu readings", format, x.size());
  }
}

// From 13 on every block says it: a stretch cut from the middle, and one whose first block is damaged, say it too, and read
// no words though they hold none of the kinds that replaced them. From 18 on each says whose body it is too (the boot, 7,
// would say 1).
void every_block_says(uint16_t format) {
  const uint16_t body = format >= 18 ? 9 : 0, whose = body != 0 ? body : 1;
  Tape w(format, body);
  for (int i = 0; i < 2000; i++) w.frame(kT0 + i * 20000, KILO_MSG_TELEMETRY, telemetry((uint16_t)i, 0));
  w.log(kT0 + 2000 * 20000, "asked for a reboot");
  std::vector<uint8_t> b = w.bytes();
  CHECK(w.f.blocks() > 2);
  for (const size_t from : {(size_t)0, (size_t)w.f.used(0)}) {
    Recording r;
    CHECK(r.open(b.data() + from, b.size() - from));
    CHECK(r.format() == format && r.facts() && r.senses() == (format >= 19) && r.of<kilo_rec_restart_t>(KILO_WALK_RECORD_RESTART).empty());
    const auto starts = r.of<kilo_rec_start_t>(KILO_WALK_RECORD_START);
    CHECK(starts.size() == r.blocks().size() && starts.back().v.clock_lo == 1000000);
    CHECKF(starts.back().v.body == body && r.body() == whose, "format %u: body %u", format, r.body());
  }
  b[record::kBlockHeader + 3] ^= 0xFF;
  Recording r;
  CHECK(open(b, &r) && r.blocks()[0].problem == Problem::Crc && r.format() == format && r.body() == whose);
}

void test_every_block_says_the_format() {
  for (uint16_t format = 13; format <= KILO_HOST_WALK_FORMAT; format++) every_block_says(format);
}

// [[bodies]]: 1 from the first boot, 2 from boot 36. START says which the build was for; the boots dated since say it of a
// recording from before START, and of a build that did not know yet.
void test_whose_body_it_is() {
  const struct { uint16_t format, says; uint32_t boot; uint16_t body; } of[] = {
      {0, 0, 7, 1}, {0, 0, 35, 1}, {0, 0, 36, 2}, {KILO_HOST_WALK_FORMAT, 1, 40, 2}, {KILO_HOST_WALK_FORMAT, 2, 3, 2}, {KILO_HOST_WALK_FORMAT, 9, 50, 9}};
  for (const auto& x : of) {
    Tape w(x.format, x.says, x.boot);
    w.frame(kT0, KILO_MSG_TELEMETRY, telemetry(1, 0));
    Recording r;
    CHECK(open(w.bytes(), &r));
    CHECKF(r.body() == x.body, "boot %u, START %u: body %u", (unsigned)x.boot, (unsigned)x.says, (unsigned)r.body());
  }
  Tape w(0, 0, 40);  // formats 13 to 17 wrote a START that ends before the body
  w.typed(KILO_WALK_RECORD_START, kT0, kilo_rec_start_t{1000000, 0, 17, 9}, "", offsetof(kilo_rec_start_t, body));
  Recording r;
  CHECK(open(w.bytes(), &r) && r.format() == 17 && r.body() == 2);
}

void test_the_file_it_is_kept_in() {
  Tape w;
  w.frame(kT0, KILO_MSG_TELEMETRY, telemetry(1, 0));
  const std::vector<uint8_t> blocks = w.bytes();
  const std::vector<uint8_t> f = as_file("{\"boot\": 7}", blocks.data(), (uint32_t)blocks.size());
  Recording r;
  CHECK(open(f, &r) && r.items().size() == 1 && r.garbage() == 0);
  CHECK(kind_of_file(f.data(), (uint32_t)f.size()) != kind_of_file(blocks.data(), (uint32_t)blocks.size()));
}

void test_a_saved_log() {
  const std::string text = "12 I Kilo mind\n1.500 I remote B6 (0x09, stand): stand\nnot a line\n";
  Recording r;
  r.open_log(text.data(), text.size());
  size_t logs = 0;
  for (const Item& i : r.items()) logs += i.kind == KILO_WALK_RECORD_LOG;
  CHECK(logs == 2 && r.items()[0].t_us == 12000 && r.chars(r.items()[0], 1) == "Kilo mind");
  CHECK(r.of<kilo_rec_key_t>(KILO_WALK_RECORD_KEY).size() == 1);
  // the recording of the same boot says each line on its own clock
  Tape w;
  w.log(782000, "Kilo mind");
  Recording rec;
  CHECK(open(w.bytes(), &rec) && start_by_log(rec, r) == 770000);
}

void test_mark_lines() {
  MarkLine m = parse_mark("end reason=FELL elapsed_ms=900 why=the body fell over");
  CHECK(m.word == "end" && m.get("reason") == "FELL" && m.get("elapsed_ms") == "900" && m.get("why") == "the body fell over");
  m = parse_mark("end ok=0 streamed=1 reason=the body left STREAM (mode STANCE)");
  CHECK(m.get("reason") == "the body left STREAM (mode STANCE)" && m.has("ok") && !m.has("why"));
  m = parse_mark("key remote B6 (0x02, stand): trick stopped");
  CHECK(m.word == "key" && m.get("text") == "remote B6 (0x02, stand): trick stopped");
}

void test_damage() {
  Tape w;
  for (int i = 0; i < 2000; i++) w.frame(kT0 + i * 20000, KILO_MSG_TELEMETRY, telemetry((uint16_t)i, 0));
  const std::vector<uint8_t> whole = w.bytes();
  std::vector<uint8_t> b = whole;
  b[record::kBlockHeader + 40] ^= 0xFF;
  Recording r;
  CHECK(open(b, &r) && r.blocks()[0].problem == Problem::Crc && r.blocks()[1].problem == Problem::None);
  CHECK(!r.items().empty() && r.items().size() < 2000);
  b.assign(whole.begin(), whole.end() - 100);  // it was still being written
  CHECK(open(b, &r) && r.blocks().back().problem == Problem::Cut && r.items().size() > 1990 && r.items().size() < 2000);
  b.assign(17, 0);
  b.insert(b.end(), whole.begin(), whole.end());
  CHECK(open(b, &r) && r.garbage() == 17 && r.items().size() == 2000);
  for (size_t n = 0; n < whole.size(); n += 997) {  // any cut at all: read or refused, never past its end
    b.assign(whole.begin(), whole.begin() + (long)n);
    Recording cut;
    if (open(b, &cut)) plays(cut);
  }
  const uint8_t junk[] = {1, 2, 3};
  CHECK(!Recording().open(junk, sizeof junk));
}

// ---- the picture filter
std::map<std::string, std::string> kept;
std::string digest(const uint8_t* p, uint32_t n) {  // (any 32 bytes that name the picture do)
  const uint32_t c = crc32(p, n);
  std::string d(32, '\0');
  std::memcpy(&d[0], &c, 4);
  std::memcpy(&d[4], &n, 4);
  return d;
}
void put(uint32_t, const uint8_t* p, uint32_t n, uint8_t* sha) {
  const std::string d = digest(p, n);
  std::memcpy(sha, d.data(), 32);
  kept[d] = std::string((const char*)p, n);
}
int32_t get(uint32_t, const uint8_t* sha, uint8_t* p, uint32_t n) {
  const auto k = kept.find(std::string((const char*)sha, 32));
  if (k == kept.end() || k->second.size() != n) return 0;
  std::memcpy(p, k->second.data(), n);
  return 1;
}

void test_pictures_out_and_back() {
  Tape w;
  std::string made;
  for (int i = 0; i < 4800; i++) {
    const uint8_t n[2] = {(uint8_t)i, (uint8_t)(i >> 8)};
    made += (char)crc32(n, 2);
  }
  for (int s = 0; s < 5; s++) {
    kilo_rec_picture_t h{};
    h.seq = (uint32_t)s, h.bytes = (uint32_t)made.size(), h.width = 80, h.height = 60;
    made[0] = (char)s;
    w.typed(KILO_WALK_RECORD_REDUCED, kT0 + s * 66000, h, made);
    w.log(kT0 + s * 66000 + 1, "between");
  }
  std::vector<uint8_t> whole = w.bytes();
  const PictureStore store = {put, get};
  const std::string piece = made.substr(1000, 24);
  const auto holds = [&](const std::vector<uint8_t>& b) { return std::string(b.begin(), b.end()).find(piece) != std::string::npos; };
  for (const bool damaged : {false, true}) {
    if (damaged) whole[record::kBlockHeader + 300] ^= 1;
    const std::vector<uint8_t> out = without_pictures(whole.data(), (uint32_t)whole.size(), store);
    CHECK(holds(whole) && !holds(out) && out.size() < whole.size() / 4);
    std::vector<uint8_t> back;
    CHECK(with_pictures(out.data(), (uint32_t)out.size(), store, &back) && back == whole);
    Recording a, b;
    CHECK(open(whole, &a) && open(out, &b) && a.items().size() == b.items().size());
  }
  const std::vector<uint8_t> out = without_pictures(whole.data(), (uint32_t)whole.size(), store);
  kept.clear();
  std::vector<uint8_t> back;
  CHECK(!with_pictures(out.data(), (uint32_t)out.size(), store, &back));
}

}  // namespace

int main() {
  test_what_went_in_comes_out();
  test_older_and_newer_structs();
  test_streams_by_name();
  test_before_the_typed_records();
  test_facts_come_from_records();
  test_the_formats_before_start();
  test_every_block_says_the_format();
  test_whose_body_it_is();
  test_the_file_it_is_kept_in();
  test_a_saved_log();
  test_mark_lines();
  test_damage();
  test_pictures_out_and_back();
  return report("reader");
}
