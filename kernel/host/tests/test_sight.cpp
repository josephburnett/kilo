// The whole of sight on made runs (made_scene.h): the made pictures through the real workers (half, points, follow on
// sight's; where_now and map_adjust on the estimator's) into a recording, and what the recording says of where he is
// held against the truth of the run. Then the recording alone: the estimator's stages run over it again
// (core/mapped.h) make the same records.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "core/mapped.h"
#include "core/replay.h"
#include "made_recording.h"
#include "power/battery.h"
#include "tests/check.h"
#include "tests/fakes.h"
#include "tests/records.h"
#include "tests/stack_rig.h"

using namespace kilo;

namespace {

const state::Body& body() {
  static const state::Body b(power::spec_moves());
  return b;
}

std::vector<Rec> records_of(const std::vector<uint8_t>& blocks) {
  std::vector<Block> bs;
  CHECK(parse_blocks(blocks.data(), blocks.size(), &bs));
  std::vector<Rec> out;
  for (Block& b : bs) out.insert(out.end(), b.recs.begin(), b.recs.end());
  return out;
}

bool of_the_map(uint8_t kind) { return kind >= KILO_WALK_RECORD_WHERE && kind <= KILO_WALK_RECORD_ACT_CHOICE; }

// What a run's WHERE records come to against where he was.
struct Came {
  int pictures = 0, lost = 0, finds = 0, keys = 0, landmarks = 0, no_body = 0;
  double place_rms = 0, place_worst = 0, place_end = 0, heading_rms = 0, heading_worst = 0, heading_end = 0;
  double place_covered = 0, heading_covered = 0;
  double seen_rms = 0;
  double share = 0, share_sd = 0;  // of his feet's push he says he goes, at the end
  int scale_held = 0;              // pictures in which something had told him how large the map is
  bool lost_at_end = false;
};

// to_map: where the run's own world lies in the map he is held against (a run begun elsewhere than the map was).
Came against_truth(const std::vector<Rec>& rs, const made::Made& m, uint32_t from_frame = 0, const state::Where* to_map = nullptr) {
  Came c;
  int covered = 0, heading_covered = 0, seen = 0;
  for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE)) {
    c.lost += (w.v.flags & KILO_WHERE_FLAGS_LOST) != 0, c.finds = w.v.finds;
    c.no_body += (w.v.flags & KILO_WHERE_FLAGS_NO_BODY) != 0;
    c.share = w.v.share / 1000.0, c.share_sd = w.v.sd_share / 1000.0, c.scale_held += (w.v.flags & KILO_WHERE_FLAGS_SCALE_HELD) != 0;
    c.lost_at_end = (w.v.flags & KILO_WHERE_FLAGS_LOST) != 0;
    if (w.v.frame < from_frame || (w.v.flags & KILO_WHERE_FLAGS_LOST)) continue;
    state::Where t = m.run->where(m.scene->light_us(w.v.frame));
    if (to_map != nullptr) {
      const double a = to_map->heading * M_PI / 180, x = t.x, y = t.y;
      t.x = to_map->x + std::cos(a) * x - std::sin(a) * y, t.y = to_map->y + std::sin(a) * x + std::cos(a) * y, t.heading += to_map->heading;
    }
    const double ex = w.v.x / 10.0 - t.x, ey = w.v.y / 10.0 - t.y, err = std::hypot(ex, ey);
    const double eh = std::remainder(w.v.heading / 100.0 - t.heading, 360.0);
    c.pictures++;
    c.place_rms += err * err, c.heading_rms += eh * eh;
    c.place_worst = std::max(c.place_worst, err), c.heading_worst = std::max(c.heading_worst, std::fabs(eh));
    c.place_end = err, c.heading_end = eh;
    // within three of his own deviations (and a mm and a twentieth of a degree of the record's rounding)
    const double sx = w.v.sd_x / 10.0 + 0.5, sy = w.v.sd_y / 10.0 + 0.5, r = w.v.corr / 127.0;
    const double a = sx * sx, b = r * sx * sy, d = sy * sy, det = a * d - b * b;
    covered += det > 0 && (d * ex * ex - 2 * b * ex * ey + a * ey * ey) / det <= 11.8;
    heading_covered += std::fabs(eh) <= 3 * (w.v.sd_heading / 100.0 + 0.05);
  }
  for (const auto& s : all<kilo_rec_seen_residual_t>(rs, KILO_WALK_RECORD_SEEN_RESIDUAL))
    if (s.v.seen > s.v.out) c.seen_rms += s.v.rms / 256.0, seen++;
  if (c.pictures > 0) {
    c.place_rms = std::sqrt(c.place_rms / c.pictures), c.heading_rms = std::sqrt(c.heading_rms / c.pictures);
    c.place_covered = (double)covered / c.pictures, c.heading_covered = (double)heading_covered / c.pictures;
  }
  if (seen > 0) c.seen_rms /= seen;
  for (const auto& k : all<kilo_rec_keyframe_t>(rs, KILO_WALK_RECORD_KEYFRAME)) c.keys += k.v.flags == KILO_MAP_ITEM_FLAGS_NEW;
  for (const auto& l : all<kilo_rec_landmark_t>(rs, KILO_WALK_RECORD_LANDMARK)) c.landmarks += (l.v.flags & KILO_MAP_ITEM_FLAGS_NEW) != 0;
  return c;
}

void print(const char* name, const Came& c) {
  std::printf("  %-14s %4d pictures | place rms %6.1f worst %6.1f end %6.1f mm, covered %3.0f%% | heading rms %5.2f worst %5.2f end %+5.2f deg, covered %3.0f%% | "
              "seen %.2f px | keys %d landmarks %d | lost %d finds %d no body %d | share %.2f +-%.2f, size told in %d\n",
              name, c.pictures, c.place_rms, c.place_worst, c.place_end, c.place_covered * 100, c.heading_rms, c.heading_worst, c.heading_end,
              c.heading_covered * 100, c.seen_rms, c.keys, c.landmarks, c.lost, c.finds, c.no_body, c.share, c.share_sd, c.scale_held);
}

// The estimator's stages over the recording alone: what they make again, in the recording's order.
std::vector<Rec> again(const std::vector<Rec>& rs, const std::vector<uint8_t>* map = nullptr) {
  const auto replay = std::make_unique<Replay>(body().numbers);
  const auto mapped = std::make_unique<Mapped>(body());
  if (map != nullptr) CHECK(mapped->begin_with(map->data(), (uint32_t)map->size()));
  replay->tells(mapped->worker());
  std::vector<Rec> out;
  const auto take = [&] {
    for (const stream::Note& n : mapped->made())
      if (of_the_map(n.kind)) out.push_back({n.kind, 0, std::string((const char*)n.data, n.len)});
  };
  for (const Rec& r : rs) {
    replay->feed(r.kind, r.t_us, (const uint8_t*)r.payload.data(), (uint32_t)r.payload.size());
    mapped->feed(r.kind, r.t_us, (const uint8_t*)r.payload.data(), (uint32_t)r.payload.size());
    take();
  }
  mapped->finish();
  take();
  return out;
}

void same_again(const char* name, const std::vector<Rec>& rs, const std::vector<uint8_t>* map = nullptr) {
  std::vector<Rec> said;
  for (const Rec& r : rs)  // (that the card took a map is the loop's to say, not the estimator's)
    if (of_the_map(r.kind) && !(r.kind == KILO_WALK_RECORD_MAP_FILE && fields<kilo_rec_map_file_t>(r).event >= KILO_MAP_FILE_EVENT_SAVED &&
                                fields<kilo_rec_map_file_t>(r).event <= KILO_MAP_FILE_EVENT_SAVE_FAILED))
      said.push_back(r);
  const std::vector<Rec> made = again(rs, map);
  size_t unlike = 0, first = said.size();
  for (size_t i = 0; i < said.size() && i < made.size(); i++)
    if (said[i].kind != made[i].kind || said[i].payload != made[i].payload) unlike++, first = std::min(first, i);
  CHECKF(!said.empty() && said.size() == made.size() && unlike == 0, "%s: %zu records of the map recorded, %zu made again, %zu unlike (the first at %zu, kind %d)", name,
         said.size(), made.size(), unlike, first, first < said.size() ? said[first].kind : -1);
}

// Each named run, as a perfect camera sees it and as his own does: where he says he is against where he was.
void test_the_named_runs() {
  struct Bound {
    const char* name;
    double place_mm, heading_deg;  // the worst he may be off
  };
  // What the chain gives, with room: a change that makes it worse shows here. The walk's is his steps': nothing tells
  // the estimator which gait pushes him, so it begins from the middle of the gaits' shares (0.92 of the push) where
  // the walk goes 0.76, and in 8 s of this room neither the floor nor the distance sensor has told the map's size:
  // he reads a fifth long, and says he is that unsure.
  const Bound bounds[] = {{"pan", 12, 1.5}, {"walk", 130, 4}, {"turn", 90, 8}, {"sway", 80, 4}, {"table", 12, 2}};
  std::printf("the whole chain, made pictures to WHERE, against truth:\n");
  for (const Bound& b : bounds)
    for (const bool his : {false, true}) {
      made::Made m;
      const made::Which which{b.name, 3, his};
      CHECK(which.make(body(), &m));
      const std::vector<uint8_t> blocks = made::recording_of(m, which.mark(), body());
      const std::vector<Rec> rs = records_of(blocks);
      const Came c = against_truth(rs, m);
      print((std::string(b.name) + (his ? ", his camera" : "")).c_str(), c);
      CHECKF(c.pictures >= 100 && c.no_body <= 1, "%s: %d pictures, %d without the body's streams", b.name, c.pictures, c.no_body);
      CHECKF(c.place_worst <= b.place_mm && c.heading_worst <= b.heading_deg, "%s%s: %.1f mm and %.2f deg off at worst", b.name, his ? " (his)" : "",
             c.place_worst, c.heading_worst);
      // (his own camera's pictures blur as he rocks and looks about: he is lost for some of them, and says so)
      CHECKF(his || (c.lost == 0 && !c.lost_at_end), "%s: lost in %d pictures", b.name, c.lost);
      CHECKF(c.place_covered >= 0.95 && c.heading_covered >= 0.9, "%s%s: he is as far off as he says in %.0f%% and %.0f%% of the pictures", b.name,
             his ? " (his)" : "", c.place_covered * 100, c.heading_covered * 100);
      if (!his) same_again(b.name, rs);
    }
}

// A hand over the lens for three seconds of a walk: he says he is lost, goes on by his steps and the gyro, and is in the
// map again when he sees it: by the looks of its landmarks, which the tracks of the pictures after it bring.
// The made pan drawn with a neck as Kilo's is (tipped forward, its servos turning less than they are told). A mind that has
// that neck is as right about where he is as on the plain pan; one left with the upright neck is told so by the residuals:
// its landmarks miss, and the lens reads short, as his first real run of sight did.
void test_a_tipped_neck() {
  ModelNumbers tipped;
  tipped.model.head.pan_tip_deg = 48, tipped.model.head.pan_lean_deg = -1, tipped.model.head.pan_scale = 0.85, tipped.model.head.tilt_scale = 0.77;
  const state::Body truth(power::spec_moves(), tipped);
  std::printf("the made pan drawn with a neck tipped 48 degrees:\n");
  double wide[2] = {0, 0}, seen[2] = {0, 0};
  for (const bool knows : {true, false}) {
    made::Made m;
    const made::Which which{"pan", 3, false};
    CHECK(which.make(truth, &m));
    const std::vector<Rec> rs = records_of(made::recording_of(m, which.mark(), knows ? truth : body()));
    const Came c = against_truth(rs, m);
    print(knows ? "the neck known" : "taken upright", c);
    double px2 = 0, sum = 0;
    for (const auto& r : all<kilo_rec_seen_residual_t>(rs, KILO_WALK_RECORD_SEEN_RESIDUAL))
      if (r.v.seen > r.v.out) sum += r.v.wide / 1e4 * r.v.wide_px2, px2 += r.v.wide_px2;
    wide[knows] = px2 > 0 ? sum / px2 : 0, seen[knows] = c.seen_rms;
    std::printf("  the lens reads %+.3f wide\n", wide[knows]);
    if (knows) CHECKF(c.pictures >= 100 && c.place_worst <= 12 && c.heading_worst <= 1.5, "the neck known: %.1f mm and %.2f deg off at worst", c.place_worst, c.heading_worst);
  }
  CHECKF(std::fabs(wide[1]) < 0.1 && wide[0] < -0.2, "the lens reads %+.3f wide with the neck known, %+.3f with it taken upright", wide[1], wide[0]);
  CHECKF(seen[0] > 1.5 * seen[1], "landmarks miss by %.2f px with the neck taken upright, %.2f with it known", seen[0], seen[1]);
}

void test_a_covered_lens() {
  made::Made m;
  const made::Which which{"walk", 3, false};
  CHECK(which.make(body(), &m));
  made::How how;
  how.dark_from = 60, how.dark_to = 105;
  const std::vector<Rec> rs = records_of(made::recording_of(m, which.mark(), body(), how));
  const Came c = against_truth(rs, m);
  print("covered lens", c);
  const auto found = all<kilo_rec_found_t>(rs, KILO_WALK_RECORD_FOUND);
  for (const auto& f : found)
    std::printf("    found at picture %u: %d looks alike, %d held; he held himself to be %.0f mm from there\n", (unsigned)f.v.frame, f.v.alike, f.v.held,
                std::hypot((f.v.x - f.v.was_x) / 10.0, (f.v.y - f.v.was_y) / 10.0));
  int lost_in = 0, lost_after = 0, looks = 0;
  for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE)) {
    const bool lost = (w.v.flags & KILO_WHERE_FLAGS_LOST) != 0;
    lost_in += lost && w.v.frame >= how.dark_from && w.v.frame <= how.dark_to + 15, lost_after += lost && w.v.frame > how.dark_to + 30;
  }
  for (const auto& t : all<kilo_rec_tracks_t>(rs, KILO_WALK_RECORD_TRACKS)) looks += t.v.looks;
  CHECKF(lost_in >= 20 && lost_after == 0 && !c.lost_at_end, "lost in %d pictures of the dark and just after, %d later", lost_in, lost_after);
  CHECKF(looks > 100, "%d looks said", looks);
  CHECKF(c.finds >= 1 && !found.empty(), "found himself %d times", c.finds);
  CHECKF(c.place_worst <= 130 && c.heading_worst <= 4, "%.1f mm and %.2f deg off at worst", c.place_worst, c.heading_worst);
  same_again("covered lens", rs);
}

// A room as a run sees it that begins at `at` of it (x, y mm, heading deg): the same room, in that run's own world.
made::Room seen_from(const made::Room& room, const state::Where& at) {
  made::Room r = room;
  const double a = at.heading * M_PI / 180, c = std::cos(a), s = std::sin(a);
  const auto turned = [&](const made::P3& p) { return made::P3{c * p.x + s * p.y, -s * p.x + c * p.y, p.z}; };
  for (made::Face& f : r.faces) f.at = turned(f.at - made::P3{at.x, at.y, 0}), f.u = turned(f.u), f.v = turned(f.v);
  return r;
}

// The map outlives a boot: what a walk made is saved, a second boot begins with it somewhere else in the room, not
// knowing where; he says he is lost, finds himself in it by its looks, and from then on says where he is in the map he
// was given. A file of another version or a damaged one is not loaded.
void test_the_map_across_a_restart() {
  const made::Room room = made::Room::furnished(3);
  std::vector<uint8_t> map, after;
  {
    made::Plan p;
    p.stand(1).look(25, 0, 40).stand(1).look(-25, 0, 40).stand(1).look(0, 0, 40).walk(6, 60).stand(1);
    made::Made m;
    m.run = std::make_unique<made::Run>(body(), p);
    m.scene = std::make_unique<made::Scene>(room, *m.run);
    m.scene->echoes(m.run.get());
    made::How how;
    how.map_after = &map;
    const std::vector<Rec> rs = records_of(made::recording_of(m, "made first boot", body(), how));
    print("first boot", against_truth(rs, m));
    const map::Stored s = map::stored(map.data(), (uint32_t)map.size());
    std::printf("    its map: %u keyframes, %u landmarks, %u bytes\n", s.keys, s.landmarks, s.bytes);
    CHECKF(s.event == KILO_MAP_FILE_EVENT_LOADED && s.keys >= 3 && s.landmarks >= 30, "%u keyframes and %u landmarks saved", s.keys, s.landmarks);
    const auto files = all<kilo_rec_map_file_t>(rs, KILO_WALK_RECORD_MAP_FILE);
    CHECK(!files.empty() && files[0].v.event == KILO_MAP_FILE_EVENT_NONE);
  }
  // the second boot: 250 mm on and 60 mm to the left of where the first began, turned 12 degrees to the right
  state::Where began;
  began.x = 250, began.y = 60, began.heading = -12;
  made::Plan p;
  p.stand(1).look(20, 0, 40).stand(1).look(-20, 0, 40).stand(1).look(0, 0, 40).walk(3, 60).stand(1);
  made::Made m;
  m.run = std::make_unique<made::Run>(body(), p);
  m.scene = std::make_unique<made::Scene>(seen_from(room, began), *m.run);
  m.scene->echoes(m.run.get());
  made::How how;
  how.map = &map, how.map_after = &after;
  const std::vector<Rec> rs = records_of(made::recording_of(m, "made second boot", body(), how));
  const auto files = all<kilo_rec_map_file_t>(rs, KILO_WALK_RECORD_MAP_FILE);
  CHECK(!files.empty() && files[0].v.event == KILO_MAP_FILE_EVENT_LOADED);
  const auto found = all<kilo_rec_found_t>(rs, KILO_WALK_RECORD_FOUND);
  CHECKF(!found.empty(), "found himself %zu times", found.size());
  const uint32_t found_at = found.empty() ? 0 : (uint32_t)found[0].v.frame;
  int lost_before = 0, lost_after = 0, before = 0;
  for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE)) {
    const bool lost = (w.v.flags & KILO_WHERE_FLAGS_LOST) != 0;
    before += w.v.frame < found_at, lost_before += lost && w.v.frame < found_at, lost_after += lost && w.v.frame > found_at + 1;
  }
  CHECKF(found_at != 0 && lost_before == before && lost_after == 0, "lost in %d of the %d pictures before he found himself (at %u), in %d after", lost_before, before,
         (unsigned)found_at, lost_after);
  const Came c = against_truth(rs, m, found_at + 2, &began);
  print("second boot", c);
  if (getenv("SIGHT_PRINT") != nullptr) {
    for (const auto& f : found) std::printf("    FOUND frame %u: was %.0f %.0f %.1f -> %.0f %.0f %.1f\n", (unsigned)f.v.frame, f.v.was_x / 10.0, f.v.was_y / 10.0, f.v.was_heading / 100.0, f.v.x / 10.0, f.v.y / 10.0, f.v.heading / 100.0);
    for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE))
      if (w.v.frame < 12 || w.v.frame % 10 == 0) {
        const state::Where t = m.run->where(m.scene->light_us(w.v.frame));
        std::printf("    %3u says %.0f %.0f %.1f (sd %.0f %.0f %.1f) flags %02x held %d; truth in his own world %.0f %.0f %.1f\n", (unsigned)w.v.frame, w.v.x / 10.0, w.v.y / 10.0, w.v.heading / 100.0,
                    w.v.sd_x / 10.0, w.v.sd_y / 10.0, w.v.sd_heading / 100.0, w.v.flags, w.v.held, t.x, t.y, t.heading);
      }
  }
  std::printf("    found at picture %u (%.1f s): %d looks alike, %d held\n", (unsigned)found_at, found_at / 15.0, found.empty() ? 0 : found[0].v.alike,
              found.empty() ? 0 : found[0].v.held);
  CHECKF(c.pictures > 60 && c.place_worst <= 120 && c.heading_worst <= 4, "in the map he was given: %.1f mm and %.2f deg off at worst over %d pictures", c.place_worst,
         c.heading_worst, c.pictures);
  const map::Stored was = map::stored(map.data(), (uint32_t)map.size()), now = map::stored(after.data(), (uint32_t)after.size());
  CHECKF(now.event == KILO_MAP_FILE_EVENT_LOADED && now.keys > was.keys, "the map after it: %u keyframes (%u before)", now.keys, was.keys);
  same_again("second boot", rs, &map);

  // A core's stack on the Pi holds every turn of the estimator's worker with half of it to spare: the whole second boot
  // over again (the card's map taken in, himself found in it, the slow side) and a map taken in and forgotten, each on
  // a stack that is measured. (A map built on the stack to be copied to its place is two and a half of a core's stacks.)
  // And both workers with the made camera that feeds them here, one inside the other, stay within one.
  const size_t again_deep = stack_used([&] { again(rs, &map); });
  const size_t forget_deep = stack_used([&] {
    FakeClock clock;
    const auto worker = std::make_unique<map::Worker>(clock, body());
    worker->begin(map.data(), (uint32_t)map.size());
    worker->step();
    worker->clear();
    worker->step();
    CHECK(worker->began() == KILO_MAP_FILE_EVENT_LOADED && worker->holds().keys == 0);
  });
  made::How once_more = how;
  once_more.map_after = nullptr;
  size_t blocks = 0;
  const size_t boot_deep = stack_used([&] { blocks = made::recording_of(m, "made second boot", body(), once_more).size(); });
  CHECKF(again_deep <= kCoreStackBytes / 2 && forget_deep <= kCoreStackBytes / 2 && blocks != 0 && boot_deep <= kCoreStackBytes,
         "the stack at its deepest: %zu bytes for the estimator over a boot that begins with a map, %zu taking a map in and forgetting it, %zu for both workers and the "
         "made camera; a core has %u", again_deep, forget_deep, boot_deep, (unsigned)kCoreStackBytes);
  std::printf("    the stack at its deepest: the estimator %zu bytes, a map taken in and forgotten %zu, both workers and the made camera %zu; a core has %u\n", again_deep,
              forget_deep, boot_deep, (unsigned)kCoreStackBytes);

  // what is not his map is not loaded
  std::vector<uint8_t> other = map, torn = map, bent = map;
  other[8] ^= 0x02;
  torn.resize(torn.size() - 100);
  bent[bent.size() / 2] ^= 0x10;
  CHECK(map::stored(other.data(), (uint32_t)other.size()).event == KILO_MAP_FILE_EVENT_OTHER_VERSION);
  CHECK(map::stored(torn.data(), (uint32_t)torn.size()).event == KILO_MAP_FILE_EVENT_DAMAGED);
  CHECK(map::stored(bent.data(), (uint32_t)bent.size()).event == KILO_MAP_FILE_EVENT_DAMAGED);
  CHECK(map::stored(nullptr, 0).event == KILO_MAP_FILE_EVENT_NONE);
  const auto e = std::make_unique<map::Estimate>();
  CHECK(!map::unpack(bent.data(), (uint32_t)bent.size(), e.get(), nullptr) && !e->loaded.any);
  const auto worker = std::make_unique<Mapped>(body());
  CHECK(!worker->begin_with(other.data(), (uint32_t)other.size()));
  // nor one whose size cannot be: as boot 60 left on the card, shrunk to nothing, whole otherwise
  const double none_long = 0.0001;
  std::vector<uint8_t> shrunk = map;
  std::memcpy(&shrunk[30], &none_long, sizeof none_long);
  CHECK(map::unpack(shrunk.data(), (uint32_t)shrunk.size(), e.get(), nullptr) && e->loaded.scale == none_long);
  FakeClock clock;
  const auto takes = std::make_unique<map::Worker>(clock, body());
  takes->begin(shrunk.data(), (uint32_t)shrunk.size());
  takes->step();
  CHECKF(takes->began() == KILO_MAP_FILE_EVENT_DAMAGED && takes->holds().keys == 0, "a shrunk map: event %d, %d keyframes", (int)takes->began(), (int)takes->holds().keys);
}

}  // namespace

int main() {
  if (getenv("SIGHT_ONLY") == nullptr) test_the_named_runs();
  if (getenv("SIGHT_ONLY") == nullptr) test_a_covered_lens();
  if (getenv("SIGHT_ONLY") == nullptr) test_a_tipped_neck();
  test_the_map_across_a_restart();
  return report("test_sight");
}
