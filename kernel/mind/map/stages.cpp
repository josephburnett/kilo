#include "map/stages.h"
#include "cross/checks.h"
#include "cross/turn.h"
#include "engine/posture.h"
#include "map/num.h"
#include "perception/range.h"
#include "util/mem.h"

namespace kilo {
namespace map {

void where_now(const state::Body& body, const vision::Tracks& tracks, const camera::Frame& frame, const cross::Samples& imu_raw,
               const state::Reading& telemetry, const state::Sent& pose, const state::OffFeet& off_feet, const Adjusted& map_adjusted, Estimate* out) {
  const ModelNumbers& n = body.numbers;
  Seen s;
  s.frame = tracks.frame, s.tracks = &tracks;
  s.number_holds = (uint32_t)n.model.follow.lost_pictures;
  Estimate::Heard& heard = out->heard;
  // What each track looks like: a look is said once, so it is kept by the track's number for as long as that number
  // is the track's.
  for (int j = 0; j < kSeen; j++)
    if (heard.kept[j].any && tracks.frame - heard.kept[j].frame > s.number_holds) heard.kept[j].any = false;
  for (int i = 0; i < tracks.n; i++) {
    int at = kNone, room = kNone;
    for (int j = 0; j < kSeen && at == kNone; j++) {
      if (!heard.kept[j].any) room = room == kNone ? j : room;
      else if (heard.kept[j].track == tracks.of[i].id) at = j;
    }
    if (at != kNone && tracks.of[i].age == 0) heard.kept[at].looked = false;  // (the number is a new track's)
    if (at == kNone && room != kNone) at = room, heard.kept[at].any = true, heard.kept[at].track = tracks.of[i].id, heard.kept[at].looked = false;
    heard.at[i] = (int16_t)at;
    if (at != kNone) heard.kept[at].frame = tracks.frame;
  }
  for (int k = 0; k < tracks.looks && k < (int)vision::Tracks::kLooks; k++) {
    const int i = tracks.look_of[k];
    if (i >= tracks.n || heard.at[i] == kNone) continue;
    mem_copy(heard.kept[heard.at[i]].look.b, tracks.look[k], sizeof(Look::b));
    heard.kept[heard.at[i]].looked = true;
  }
  for (int i = 0; i < tracks.n; i++) {
    heard.looked[i] = heard.at[i] != kNone && heard.kept[heard.at[i]].looked;
    if (heard.looked[i]) heard.look[i] = heard.kept[heard.at[i]].look;
  }
  s.looks = heard.look, s.looked = heard.looked;
  const bool dated = frame.seq == tracks.frame && frame.t_us != 0 && imu_raw.size() > 0;
  const double t_us = (double)frame.t_us - n.sources.camera.lag_ms * 1000, gap_us = n.loops.cross.gap_ms * 1000.0;
  // the servos are as far behind their keys as [model] says: his feet's push is taken that much earlier
  const double behind = (body.servo_lag_ms + body.servo_tau_ms) / KILO_TICK_MS;
  double tick = 0, ahead = heard.ahead_mm;
  if (dated) {
    tick = imu_raw.tick_at(t_us);
    const double at = tick - behind;
    ahead = pose.at((uint16_t)(int64_t)(at < 0 ? 0 : at)).ahead_mm;
  }
  // which way is up in the sensor's axes at the picture: the last reading's attitude, carried on by the gyro
  double pitch = 0, roll = 0;
  cross::Up up = cross::up_of(0, 0);
  s.level = dated && telemetry.any() && telemetry.settled && !telemetry.failed();
  if (s.level) {
    up = cross::up_of(telemetry.t.pitch / 16.0, telemetry.t.roll / 16.0);
    if ((double)telemetry.at_us < t_us) cross::carry(imu_raw, (double)telemetry.at_us, t_us, gap_us, &up);
    cross::attitude_of(up, &pitch, &roll);
  }
  if (dated && heard.any && t_us > heard.t_us) {
    s.dt_s = (t_us - heard.t_us) / 1e6;
    // the turn about up: the sensor turns about its x at the roll rate, about its y at minus the pitch rate, about z
    // at the yaw rate (cross/turn.h); what it reads at rest by the model is taken off
    const auto& off = n.sources.gyro.offset_dps;
    double turned = 0, fastest = 0;
    s.body = cross::over(imu_raw, heard.t_us, t_us, gap_us, [&](double dt, const double* rate) {
      turned += dt * ((rate[1] - off[1]) * up.x - (rate[0] - off[0]) * up.y + (rate[2] - off[2]) * up.z);
      for (int k = 0; k < 3; k++) fastest = d_max(fastest, d_fabs(rate[k]));
    });
    s.turned_rad = turned * kRad, s.rate_dps = fastest;
    s.push_mm = s.body ? ahead - heard.ahead_mm : 0;
    const double from = imu_raw.tick_at(heard.t_us) - 2 * behind, to = tick - behind;
    s.stepping = from < 0 || pose.legs_moved((uint16_t)(int64_t)from, (uint16_t)(int64_t)to);
  }
  if (dated) heard.any = true, heard.t_us = t_us, heard.ahead_mm = ahead;
  if (s.level) {
    state::Where how;
    state::body_attitude(body, pitch, roll, &how);
    how.height = cross::height_at(body, pose, telemetry, (uint16_t)(int64_t)tick, how.pitch, how.roll);
    double pan[2], tilt[2];
    cross::head_turned(body, pose, tick, tick, pan, tilt);
    s.view = view_of(body, how, {pan[1], tilt[1]});
    // (how far off level, by the small-angle rule: enough to tell tipped over from standing)
    s.tilt_deg = d_fabs(how.pitch) > 90 || d_fabs(how.roll) > 90 ? 180.0f : (float)d_sqrt(how.pitch * how.pitch + how.roll * how.roll);
    // what the distance sensor read, when that is an echo and of now (perception/range.h says what an echo is)
    uint16_t echo_mm = 0;
    const bool now = t_us - (double)telemetry.at_us < 1e6 / 10;
    s.range = perception::Range::echo_of(n.loops.range, telemetry.t, &echo_mm) && now;
    s.range_mm = (float)echo_mm;
    heard.range_fresh = now && (telemetry.t.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) != 0;
    heard.how = how, heard.head = {pan[1], tilt[1]};
  }
  heard.range_fresh = heard.range_fresh && s.level, heard.range_echo = s.range, heard.range_mm = s.range_mm;
  heard.level = s.level;
  s.thrown = off_feet.moves() || off_feet.count != heard.off_feet;
  heard.posed = off_feet.by == KILO_OFF_FEET_POSED;
  const double level = n.loops.footing.level_deg;
  heard.tipped = !heard.posed && (d_fabs(heard.how.pitch) > level || d_fabs(heard.how.roll) > level);
  const bool in_hand = off_feet.by == KILO_OFF_FEET_HAND || off_feet.by == KILO_OFF_FEET_LIMP;
  if (in_hand && !heard.in_hand) heard.lifted++;
  heard.in_hand = in_hand;
  heard.off_feet = off_feet.count;
  heard.mode_began = off_feet.began;
  step(body, s, map_adjusted, out);
}

void map_adjust(const state::Body& body, const Estimate& where, AdjustWork& work, Adjusted* out) { adjust(body, where, &work, out); }

void around_of(const Estimate& e, const Gridded& grid, const Chosen& chosen, uint64_t t_us, uint64_t floor_us, state::Around* out) {
  out->grid = grid.own;
  const kilo_rec_range_grid_residual_t& r = grid.told.r;
  // (the reading is of what the grid has standing there: no further than a cell beyond it, and no nearer than a quarter
  // of one, which is how well a cell says where a thing's face is. Nearer, something else has come before it.)
  const double cell = grid.own.cell_mm * e.scale;
  out->range_known = grid.told.range && r.frame == e.frame && (r.flags & KILO_RANGE_GRID_FLAGS_EXPECTED) != 0 && r.off <= cell && r.off >= -cell / 4;
  out->footing = grid.footed.now;
  out->footing.t_us = floor_us;
  out->choice = chosen.now;
  state::Here& h = out->here;
  double cov[3][3];
  e.world(&h.x, &h.y, cov);
  h.any = e.began, h.lost = e.astray(), h.jumps = grid.jumps, h.t_us = t_us, h.frame = e.frame;
  h.x_sd = d_sqrt(cov[0][0]), h.y_sd = d_sqrt(cov[1][1]);
  h.heading = e.th / kRad, h.heading_sd = d_sqrt(cov[2][2]) / kRad;
  h.speed = e.told.w.speed, h.speed_sd = h.speed * (e.share() > 0 ? e.share_sd() / e.share() : 0);
  h.gyro_drift_dps = e.drift / kRad, h.gyro_drift_sd = d_sqrt(e.P[3][3]) / kRad;
  h.step_share = e.share(), h.step_share_sd = e.share_sd();
  // the landmarks: the placed ones, those he follows now first, as many as the table holds
  state::Landmarks& to = out->landmarks;
  to.n = 0;
  for (int pass = 0; pass < 2; pass++)
    for (int i = 0; i < kLandmarks && to.n < state::Landmarks::kMost; i++) {
      const Landmark& l = e.landmark[i];
      if (!l.placed() || (l.track != kNoTrack) != (pass == 0)) continue;
      float p[3];
      if (!e.place(l, p)) continue;
      state::Landmark& a = to.of[to.n++];
      a = state::Landmark();
      a.id = l.first_track, a.x = p[0], a.y = p[1], a.z = p[2], a.frame = l.seen_frame, a.missed = l.gone;
      // unsure along the line from its keyframe: its distance's deviation, and the map's size
      const Key& k = e.key[l.key];
      const Camera c = camera_at(k.x, k.y, k.th, k.view, e.scale);
      float d[3];
      mul(c.R, l.m, d);
      const double far = e.scale / l.rho, rel2 = l.var / ((double)l.rho * l.rho) + e.scale_var / (e.scale * e.scale);
      const double var = far * far * rel2;
      a.cov[0] = (float)(var * d[0] * d[0]), a.cov[1] = (float)(var * d[0] * d[1]), a.cov[2] = (float)(var * d[0] * d[2]);
      a.cov[3] = (float)(var * d[1] * d[1]), a.cov[4] = (float)(var * d[1] * d[2]), a.cov[5] = (float)(var * d[2] * d[2]);
    }
}

}  // namespace map
}  // namespace kilo
