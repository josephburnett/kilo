// The camera over the host channel (net/host_server.h): its state, and a frame at a time to whoever asks.
#include "net/host_server.h"
#include "util/mem.h"

namespace kilo {

void HostServer::camera_status(uint32_t i, uint8_t seq, uint64_t now) {
  if (camera_ == nullptr)
    return result(i, seq, KILO_HOST_MSG_CAMERA_REQ, KILO_HOST_RESULT_CODE_UNSUPPORTED, "no camera on this mind");
  camera::Counters c;
  camera_->counters(&c);
  auto ms = [this](uint64_t us) { return us > start_us_ ? (uint32_t)((us - start_us_) / 1000u) : 0u; };
  kilo_host_camera_status_t s;
  mem_zero(&s, sizeof s);
  s.now = camera_now_->now();
  s.clock_ms = ms(now);
  s.seq = c.seq;
  s.frame_ms = ms(c.t_us);
  s.first_ms = ms(c.first_us);
  s.frames = c.frames;
  s.dropped = c.dropped;
  s.short_frames = c.short_frames;
  s.rx_errors = c.rx_errors;
  s.rx_status = c.rx_status;
  s.interrupts = c.interrupts;
  s.isr_max_us = c.isr_max_us;
  s.hold_max_us = c.hold_max_us;
  reply(i, seq, &s, sizeof s, KILO_HOST_MSG_CAMERA_STATUS);
}

void HostServer::camera_fetch(uint32_t i, uint8_t seq, const uint8_t* p, uint64_t now) {
  constexpr uint8_t kType = KILO_HOST_MSG_CAMERA_FETCH;
  if (camera_ == nullptr) return result(i, seq, kType, KILO_HOST_RESULT_CODE_UNSUPPORTED, "no camera on this mind");
  if (shot_.client >= 0 && shot_.client != (int32_t)i)
    return result(i, seq, kType, KILO_HOST_RESULT_CODE_BUSY, "another client is being sent a frame");
  camera_stop();  // this client's one before, if it was not at its end
  uint32_t after;
  mem_copy(&after, p, sizeof after);
  kilo_host_camera_frame_t f;
  mem_zero(&f, sizeof f);
  uint8_t state = camera_now_->now().state;
  if (state == KILO_CAMERA_STATE_ABSENT || state == KILO_CAMERA_STATE_FAILED) {
    f.result = KILO_CAMERA_FETCH_RESULT_NO_CAMERA;
  } else if (!camera_->hold(after, &shot_.frame)) {
    f.result = KILO_CAMERA_FETCH_RESULT_NOT_YET;
  } else {
    const camera::Frame& s = shot_.frame;
    shot_.client = (int32_t)i;
    shot_.offset = 0;
    shot_.moved_us = now;
    f.result = KILO_CAMERA_FETCH_RESULT_OK;
    f.format = KILO_CAMERA_FORMAT_GBRG10P;
    f.width = s.width;
    f.height = s.height;
    f.seq = s.seq;
    f.t_us_lo = (uint32_t)s.t_us;
    f.t_us_hi = (uint32_t)(s.t_us >> 32);
    f.bytes = camera::packed_bytes(s);
  }
  reply(i, seq, &f, sizeof f, KILO_HOST_MSG_CAMERA_FRAME);
}

void HostServer::camera_stop() {
  if (shot_.client < 0) return;
  shot_.client = -1;
  camera_->release(shot_.frame);
}

// The next chunks of the frame, as many as a recording's download gets, packed as they go: a chunk is 184 pixels.
void HostServer::pump_camera(uint64_t now) {
  uint32_t i = (uint32_t)shot_.client;
  uint32_t total = camera::packed_bytes(shot_.frame);
  uint32_t chunks = rec_ != nullptr && rec_->recording() ? kFetchChunksRecording : kFetchChunks;
  for (uint32_t k = 0; k < chunks && shot_.offset < total; k++) {
    if (room(i) < KILO_HOST_CAMERA_DATA_MAX_LEN + kHostOverhead) break;
    kilo_host_camera_data_t d;
    d.seq = shot_.frame.seq;
    d.offset = shot_.offset;
    uint32_t n = total - shot_.offset < sizeof d.data ? total - shot_.offset : (uint32_t)sizeof d.data;
    camera::pack(shot_.frame, shot_.offset, d.data, n);
    if (!push(i, KILO_HOST_MSG_CAMERA_DATA, &d, KILO_HOST_CAMERA_DATA_MIN_LEN + n)) break;
    shot_.offset += n;
    shot_.moved_us = now;
    stats_.camera_bytes_sent += n;
  }
  if (shot_.offset >= total) {
    stats_.camera_frames_sent++;
    camera_stop();
  } else if (now - shot_.moved_us > link_.config().laptop_stall_us) {
    drop(i, "too slow: it stopped reading in the middle of a camera frame");  // the frame is not held for ever
  }
}

}  // namespace kilo
