#include "vision/worker.h"
#include "camera/sensor.h"
#include "state/kilo.h"
#include "util/mem.h"

namespace kilo {
namespace vision {

namespace {

template <class Grey>
const uint8_t* bytes(const Grey& p, uint32_t* n) {
  *n = (uint32_t)p.width * p.height;
  return p.px;
}
const uint8_t* bytes(const Packed& p, uint32_t* n) {
  *n = (uint32_t)p.width * p.height / 4u * 5u;
  return p.data;
}

}  // namespace

Worker::Worker(Clock& clock, camera::Camera& camera, const state::Body& body)
    : stream::Worker(clock, body, KILO_SHED_WHY_SIGHT, kSightCore), camera_(camera) {}

bool Worker::work(bool closed) {
  camera::Frame f;
  const bool any = !closed && camera_.hold(last_seq_, &f);
  take_body();
  if (!any) return !closed && moves();
  last_seq_ = f.seq;
  notes_.put(KILO_WALK_RECORD_FRAME, kilo_rec_frame_t{f.seq, (uint32_t)f.t_us, (uint32_t)(f.t_us >> 32)});
  // (the next frame: as soon as the shorter of the frame set and the one in force has it; while the sensor has not said how
  // long its frame is, as often as the camera's start said)
  const uint8_t fps = camera_.found().fps;
  const uint32_t unsaid = 1000000u / (fps != 0 ? fps : 1u);
  const uint32_t set_us = registers_.frame_lines != 0 ? picture_us(runner_.body(), registers_) : unsaid;
  const uint32_t force_us = light_.exposed.frame_lines != 0 ? picture_us(runner_.body(), light_.exposed) : unsaid;
  uint64_t next = f.t_us + (set_us < force_us ? set_us : force_us);
  if (runner_.run<streams::Reduce>(f.seq, next, reduced_.claim(), f)) {
    reduced_.publish();
    const Reduced* before = reduced_.back(1);
    if (before != nullptr && runner_.run<streams::SelfMotion>(f.seq, next, motion_.claim(), *reduced_.back(0), *before, work_)) {
      motion_.publish();
      const SelfMotionResult* m = motion_.back(1);
      if (m != nullptr && runner_.run<streams::SightCheck>(m->motion.seq, next, &sight_, *m, samples_, sent_) && sight_.any) {
        notes_.put(KILO_WALK_RECORD_SIGHT_EXPECTED, sight_.expected);
        if (sight_.seen) notes_.put(KILO_WALK_RECORD_SIGHT_RESIDUAL, sight_.residual);
      }
    }
  }
  if (runner_.run<streams::Half>(f.seq, next, half_.claim(), f)) {
    half_.publish();
    track(*half_.back(0), f.seq, next);
  }
  if (__atomic_load_n(&in_use_, __ATOMIC_ACQUIRE) != 0 && raw_every_.due(f.t_us) && runner_.run<streams::RawPack>(f.seq, next, raw_.claim(), f)) {
    raw_.publish();
    raw_every_.took(f.t_us);
  }
  camera_.release(f);
  const uint64_t now = clock_.now_us();
  const uint32_t limit_us = numbers_.loops.sight.exposure_us;
  if (now + limit_us <= next) set_camera(f.seq, limit_us);
  return true;
}

// The points of a working picture and the tracks through it. A stage left out (its budget, the time to the next picture)
// leaves the ones after it what there is: with no points the tracks there are are still followed.
void Worker::track(const Working& w, uint32_t seq, uint64_t next) {
  take_body();  // (what came of the body while the stages before ran)
  const Working* before = half_.back(1);
  const bool lit = runner_.run<streams::Light>(seq, next, &light_, w, before != nullptr ? *before : no_picture_, samples_, sent_, registers_);
  if (lit && light_.any) {
    kilo_rec_sight_light_t l;
    record_of(light_, &l);
    notes_.put(KILO_WALK_RECORD_SIGHT_LIGHT, l);
    if (light_.expected) {
      kilo_rec_light_expected_t e;
      kilo_rec_light_residual_t r;
      record_of(light_, &e, &r);
      notes_.put(KILO_WALK_RECORD_LIGHT_EXPECTED, e);
      notes_.put(KILO_WALK_RECORD_LIGHT_RESIDUAL, r);
    }
    if (light_.asked) {
      kilo_rec_expose_t x;
      record_of(light_, &x);
      notes_.put(KILO_WALK_RECORD_EXPOSE, x);
    }
    if (light_.needs_us != 0) __atomic_store_n(&gathered_us_, light_.needs_us, __ATOMIC_RELAXED);
  }
  if (!lit || !runner_.run<streams::Points>(seq, next, &points_, w, followed_, samples_, sent_, light_, points_work_)) {
    points_.seq = seq;
    points_.say = TracksSay::OK;
    points_.n = 0;
    points_.blur = 0xFFFF;
  } else {
    notes_.put(KILO_WALK_RECORD_POINTS, kilo_rec_points_t{seq, (uint8_t)points_.say, points_.n, points_.level, points_.blur});
  }
  const SelfMotionResult* m = motion_.back(0);
  kilo_rec_tracks_t* to = tracks_.claim();
  if (!runner_.run<streams::Follow>(seq, next, to != nullptr ? &followed_ : nullptr, w, points_, m != nullptr ? *m : no_motion_, samples_, reading_, sent_, follow_work_))
    return;
  record_of(followed_, to);
  tracks_.publish();
  if (map_ != nullptr) map_->hand(followed_.tracks, w.t_us, (uint32_t)(next - w.t_us));
  if (runner_.run<streams::TracksCheck>(seq, next, &tracks_off_, followed_, m != nullptr ? *m : no_motion_) && tracks_off_.any)
    notes_.put(KILO_WALK_RECORD_TRACKS_RESIDUAL, tracks_off_.residual);
}

// Between frames: the frame is longer than its own and he begins to move: its own length is asked for at once.
bool Worker::moves() {
  if (control_ != KILO_EXPOSE_RESULT_SET || !light_moves(runner_.body(), samples_, sent_, registers_, clock_.now_us(), &light_)) return false;
  kilo_rec_expose_t x;
  record_of(light_, &x);
  notes_.put(KILO_WALK_RECORD_EXPOSE, x);
  set_camera(last_seq_, numbers_.loops.sight.exposure_us);
  return true;
}

// What the loop asks goes to the sensor, and the sensor is read: after a write always, else while its own automatics set
// it, and until it has answered once. left_us: the time there is for all of it on the control bus.
void Worker::set_camera(uint32_t seq, uint32_t left_us) {
  const uint64_t start = clock_.now_us();
  const auto& set = numbers_.loops.light;
  const auto said = [&](uint8_t result, const camera::Exposure& e) {
    const uint64_t took = clock_.now_us() - start;
    notes_.put(KILO_WALK_RECORD_EXPOSURE_SET, kilo_rec_exposure_set_t{seq, (uint16_t)(took < 0xFFFF ? took : 0xFFFF), e.frame_lines, result, e.by_hand, fails_});
  };
  if (control_ == KILO_EXPOSE_RESULT_SET && set.control == 0) control_ = KILO_EXPOSE_RESULT_OWN_LEFT;
  if (control_ == KILO_EXPOSE_RESULT_SET && (fails_in_row_ >= (uint32_t)set.tries || light_.deaf >= (uint32_t)set.deaf_changes)) giving_up_ = true;
  bool gave_up = false;
  if (giving_up_ && (registers_.by_hand == 0 || camera::sensor::own(camera_, (uint32_t)numbers_.model.camera.frame_lines, &left_us)))
    giving_up_ = false, gave_up = true, control_ = KILO_EXPOSE_RESULT_GAVE_UP, said_own_ = false;
  const bool write = control_ == KILO_EXPOSE_RESULT_SET && !giving_up_ && registers_.lines_q4 != 0 && light_.ask.lines_q4 != 0 &&
                     !camera::sensor::same(light_.ask, registers_);
  uint8_t result = KILO_EXPOSE_RESULT_SET;
  if (write) result = camera::sensor::set(camera_, light_.ask, registers_, &left_us);
  camera::Exposure e = registers_;
  const bool own = registers_.by_hand != (camera::sensor::kExposureByHand | camera::sensor::kGainByHand);
  if (write || own || gave_up || registers_.lines_q4 == 0 || !asked_) camera::sensor::read(camera_, line_ns(runner_.body()), &left_us, &e);
  if (write) {
    if (e.lines_q4 == 0) result = KILO_EXPOSE_RESULT_REFUSED;
    else if (result == KILO_EXPOSE_RESULT_SET && !camera::sensor::same(light_.ask, e)) result = KILO_EXPOSE_RESULT_DIFFERS;
    if (result != KILO_EXPOSE_RESULT_SET) fails_++, fails_in_row_++;
    else fails_in_row_ = 0;
    said(result, e);
  } else if (control_ != KILO_EXPOSE_RESULT_SET && !said_own_ && e.lines_q4 != 0) {
    said_own_ = true;  // once: the sensor's automatics have it, and why
    said(control_, e);
  }
  registers_ = e;
  if (asked_ && e.lines_q4 == exposed_.lines_q4 && e.gain_q4 == exposed_.gain_q4) return;
  const uint64_t took = clock_.now_us() - start;
  notes_.put(KILO_WALK_RECORD_EXPOSURE, kilo_rec_exposure_t{seq, (uint32_t)start, (uint16_t)(took < 0xFFFF ? took : 0xFFFF),
                                                            e.lines_q4, e.gain_q4, e.line_ns});
  asked_ = true;
  exposed_ = e;
  if (light_.needs_us == 0) __atomic_store_n(&gathered_us_, camera::gathered_us(e), __ATOMIC_RELAXED);
}

// One part of the oldest picture waiting; false when there is none (or it had no room: it is let go).
template <typename C>
bool Worker::send(record::Recorder& rec, C& from, uint32_t* at, uint8_t kind, uint8_t format, uint32_t unsaved_seq,
                  uint32_t card_pct) {
  const auto* p = from.front();
  if (p == nullptr) return false;
  uint32_t total = 0;
  const uint8_t* data = bytes(*p, &total);
  if (total == 0 || (*at == 0 && !rec.admit(numbers_, kind, p->seq, unsaved_seq, card_pct))) {
    from.pop();
    return false;
  }
  kilo_rec_picture_t h;
  mem_zero(&h, sizeof h);
  h.seq = p->seq;
  h.offset = *at;
  h.bytes = total;
  h.width = p->width;
  h.height = p->height;
  h.format = format;
  uint32_t n = total - *at < KILO_HOST_RECORD_PICTURE_PART ? total - *at : KILO_HOST_RECORD_PICTURE_PART;
  rec.picture(kind, h, data + *at, n);
  *at += n;
  if (*at >= total) {
    *at = 0;
    from.pop();
  }
  return true;
}

// A working picture the filter takes, as any other; the others are let go, and all of them while sight is not in use.
bool Worker::send_half(record::Recorder& rec, uint32_t unsaved_seq, uint32_t card_pct) {
  const Working* p = half_.front();
  const bool in_use = __atomic_load_n(&in_use_, __ATOMIC_ACQUIRE) != 0;
  while (half_at_ == 0 && p != nullptr && (!in_use || (!in_session_ && !half_every_.due(p->t_us)))) {
    half_.pop();
    p = half_.front();
  }
  if (p == nullptr) return false;
  const bool begins = half_at_ == 0;
  const uint64_t t_us = p->t_us;
  if (!send(rec, half_, &half_at_, KILO_WALK_RECORD_HALF, KILO_CAMERA_FORMAT_GREY8, unsaved_seq, card_pct)) return false;
  if (begins) {
    half_every_.took(t_us);
    if (in_session_) session_pictures_++;
  }
  return true;
}

void Worker::session(record::Recorder& rec, bool on, uint64_t now_us, uint8_t why) {
  if (!on && !in_session_) return;
  const uint32_t lasts_s = (uint32_t)numbers_.loops.sight.session_s;
  if (on) {
    session_from_us_ = now_us, session_ends_us_ = now_us + lasts_s * 1000000ull;
    session_pictures_ = 0;
  }
  in_session_ = on;
  rec.session(on);
  const kilo_rec_sight_session_t r = {on ? (uint8_t)KILO_SIGHT_SESSION_EVENT_BEGAN : why,
                                      (uint16_t)(on ? lasts_s : (now_us - session_from_us_) / 1000000u), session_pictures_};
  rec.typed(KILO_WALK_RECORD_SIGHT_SESSION, &r, sizeof r);
}

void Worker::record(record::Recorder& rec, uint64_t now_us, uint32_t unsaved_seq, uint32_t card_pct) {
  if (in_session_ && now_us >= session_ends_us_) session(rec, false, now_us, KILO_SIGHT_SESSION_EVENT_TIME);
  take(rec, now_us);
  while (const SelfMotionResult* m = motion_.front()) {
    rec.typed(KILO_WALK_RECORD_MOTION, &m->motion, sizeof m->motion);
    if (blocks_every_.due(now_us)) {
      blocks_every_.took(now_us);
      if (rec.admit(numbers_, KILO_WALK_RECORD_BLOCKS, m->motion.seq, unsaved_seq, card_pct)) {
        kilo_rec_blocks_t b;
        record_of(*m, &b);
        rec.blocks(b);
      }
    }
    motion_.pop();
  }
  while (const kilo_rec_tracks_t* t = tracks_.front()) {
    if (rec.admit(numbers_, KILO_WALK_RECORD_TRACKS, t->seq, unsaved_seq, card_pct)) rec.tracks(*t);
    tracks_.pop();
  }
  // (a whole frame packed before sight went out of use is let go, unless it is under way)
  if (raw_at_ == 0 && raw_.front() != nullptr && __atomic_load_n(&in_use_, __ATOMIC_ACQUIRE) == 0) raw_.pop();
  if (!send(rec, reduced_, &reduced_at_, KILO_WALK_RECORD_REDUCED, KILO_CAMERA_FORMAT_GREY8, unsaved_seq, card_pct) &&
      !send_half(rec, unsaved_seq, card_pct))
    send(rec, raw_, &raw_at_, KILO_WALK_RECORD_RAW, KILO_CAMERA_FORMAT_GBRG10P, unsaved_seq, card_pct);
}

}  // namespace vision
}  // namespace kilo
