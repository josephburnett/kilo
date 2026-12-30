// The whole of sight in a dim made room (made_scene.h, as dim as his own was in boot 58): the walk past boxes through the
// real workers into a recording, once with the sensor left where its automatics stood (14.76 ms, gain 15.5) and once with the
// mind setting it ([loops.light]). Held to what the recording says: brighter pictures while he stands, none smeared past the
// bound while he walks, points followed, landmarks placed, and himself not lost.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include "made_recording.h"
#include "power/battery.h"
#include "tests/check.h"
#include "tests/fakes.h"
#include "tests/records.h"
#include "vision/light.h"

using namespace kilo;

namespace {

const state::Body& body() {
  static const state::Body b(power::spec_moves());
  return b;
}

struct Came {
  int pictures = 0, used = 0, dark = 0, blurred = 0, landmarks = 0, placed = 0, lost = 0, wheres = 0, sets = 0, by_hand = 0;
  double tracks = 0, level_still = 0, level_moving = 0, exposure_most_ms = 0, smeared_most_px = 0;
  int still = 0, moving = 0, long_frames = 0;
};

Came run(bool sets) {
  made::Made m;
  made::Seeing seeing = made::Seeing::his(body());
  seeing.exposure_ms = body().numbers.loops.light.turn_least_ms;  // where the sensor's automatics stood
  const double own_gain = body().numbers.model.camera.gain_most;
  // (without the sensor's word a made frame is the room's light as it is: the gain goes into the room, and the noise is his at that gain)
  seeing.light = sets ? made::Seeing::kDim : made::Seeing::kDim * own_gain;
  seeing.noise = 8 * vision::noise_at(body(), own_gain, 10);
  CHECK(made::named("walk", 3, body(), &m, nullptr, &seeing));
  made::How how;
  how.sets = sets, how.own_gain = own_gain;
  std::vector<Block> bs;
  const std::vector<uint8_t> blocks = made::recording_of(m, "made dim", body(), how);
  CHECK(parse_blocks(blocks.data(), blocks.size(), &bs));
  std::vector<Rec> rs;
  for (Block& b : bs) rs.insert(rs.end(), b.recs.begin(), b.recs.end());
  Came c;
  const double own = body().numbers.model.camera.frame_lines;
  for (const auto& l : all<kilo_rec_sight_light_t>(rs, KILO_WALK_RECORD_SIGHT_LIGHT)) {
    const bool still = (l.v.flags & KILO_LIGHT_FLAGS_STILL) != 0;
    (still ? c.level_still : c.level_moving) += l.v.level, (still ? c.still : c.moving)++;
    c.exposure_most_ms = std::max(c.exposure_most_ms, l.v.lines / 16.0 * l.v.line_ns / 1e6);
    c.long_frames += l.v.frame_lines > 1.5 * own, c.by_hand += (l.v.flags & KILO_LIGHT_FLAGS_BY_HAND) != 0;
  }
  c.level_still /= std::max(c.still, 1), c.level_moving /= std::max(c.moving, 1);
  for (const auto& p : all<kilo_rec_points_t>(rs, KILO_WALK_RECORD_POINTS)) {
    c.dark += p.v.say == KILO_TRACKS_SAY_DARK, c.blurred += p.v.say == KILO_TRACKS_SAY_BLURRED;
    if (p.v.say == KILO_TRACKS_SAY_OK && p.v.blur != 0xFFFF) c.smeared_most_px = std::max(c.smeared_most_px, p.v.blur / 16.0);
  }
  for (const auto& t : all<kilo_rec_tracks_t>(rs, KILO_WALK_RECORD_TRACKS)) c.pictures++, c.used += t.v.say == KILO_TRACKS_SAY_OK, c.tracks += t.v.n;
  c.tracks /= std::max(c.pictures, 1);
  for (const auto& l : all<kilo_rec_landmark_t>(rs, KILO_WALK_RECORD_LANDMARK)) c.landmarks++, c.placed += (l.v.flags & KILO_MAP_ITEM_FLAGS_NEW) != 0;
  for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE)) c.wheres++, c.lost += (w.v.flags & KILO_WHERE_FLAGS_LOST) != 0;
  for (const auto& s : all<kilo_rec_exposure_set_t>(rs, KILO_WALK_RECORD_EXPOSURE_SET)) c.sets += s.v.result == KILO_EXPOSE_RESULT_SET;
  std::printf("  %-22s %d pictures (%d used, %d dark, %d blurred), level %.0f still (%d) and %.0f moving (%d), exposure up to %.1f ms, %d long frames; "
              "%.1f tracks a picture, %d landmark records (%d placed), lost in %d of %d; smeared %.1f px at most in a used one\n",
              sets ? "the mind sets it:" : "left as it stood:", c.pictures, c.used, c.dark, c.blurred, c.level_still, c.still, c.level_moving, c.moving,
              c.exposure_most_ms, c.long_frames, c.tracks, c.landmarks, c.placed, c.lost, c.wheres, c.smeared_most_px);
  return c;
}

void test_a_dim_room() {
  const Came own = run(false), set = run(true);
  // left as it stood: the picture the automatics gave him, and its registers never written
  CHECKF(own.sets == 0 && own.by_hand == 0 && own.level_still <= 14 && own.exposure_most_ms < 15, "level %.0f, %.1f ms", own.level_still, own.exposure_most_ms);
  // the mind's: by hand for nearly every picture, a longer exposure and so a brighter picture while he stands
  CHECKF(set.sets >= 1 && set.by_hand >= set.pictures * 9 / 10, "%d writes taken, %d pictures by hand of %d", set.sets, set.by_hand, set.pictures);
  CHECKF(set.exposure_most_ms > 55 && set.level_still >= 2.5 * own.level_still, "level %.0f against %.0f, %.1f ms", set.level_still, own.level_still,
         set.exposure_most_ms);
  // New corners are taken only from the sharp ones, which with so little light is every second picture of the walk; tracks are
  // followed through nearly all of them: few are smeared past what follow takes, or too dark.
  CHECKF(set.smeared_most_px <= body().numbers.model.points.blur_px && set.used * 20 >= set.pictures * 19 && set.dark * 20 <= set.pictures,
         "%.1f px, %d of %d used, %d dark, %d too smeared for new corners", set.smeared_most_px, set.used, set.pictures, set.dark, set.blurred);
  // points are followed and landmarks placed in the dim room, many times what the sensor left as it stood gives, and he is not lost
  CHECKF(set.tracks >= 30 && set.tracks >= 3 * own.tracks && set.placed >= 40 && set.placed >= 3 * own.placed && set.lost == 0,
         "%.1f tracks a picture (%.1f), %d landmarks placed (%d), lost in %d of %d", set.tracks, own.tracks, set.placed, own.placed, set.lost, set.wheres);
}

}  // namespace

int main() {
  test_a_dim_room();
  return report("dim");
}
