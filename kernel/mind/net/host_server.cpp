#include "net/host_server.h"
#include "proto/kilo_names.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"

namespace kilo {

namespace {

constexpr uint32_t kKeepaliveUs = KILO_HOST_KEEPALIVE_TIMEOUT_MS * 1000u;
constexpr uint32_t kBodyLostUs = KILO_BODY_LOST_MS * 1000u;
constexpr uint32_t kResultTextMax = KILO_HOST_RESULT_MAX_LEN - 2;

}  // namespace

HostServer::HostServer(Listener& listener, SerialLink& link, Serial& serial, Clock& clock, Log& log, LogRing& ring,
                       uint32_t mind_build)
    : listener_(listener),
      link_(link),
      serial_(serial),
      clock_(clock),
      log_(log),
      ring_(ring),
      mind_build_(mind_build),
      start_us_(clock.now_us()) {}

void HostServer::attach_flasher(Flasher& flasher, FlashImage& image) {
  flasher_ = &flasher;
  image_ = &image;
  flash_sent_ = flasher.changes();
}

void HostServer::attach_updater(KernelUpdater& updater) {
  updater_ = &updater;
  update_sent_ = updater.changes();
}

void HostServer::set_keys(const AuthorizedKey* keys, uint32_t n, Random& random) {
  keys_ = keys;
  n_keys_ = keys != nullptr ? n : 0;
  random_ = &random;
}

uint32_t HostServer::clients() const {
  uint32_t n = 0;
  for (const Client& c : clients_) n += c.open && c.phase == Phase::Open ? 1u : 0u;
  return n;
}

uint32_t HostServer::connections() const {
  uint32_t n = 0;
  for (const Client& c : clients_) n += c.open ? 1u : 0u;
  return n;
}

// ---- the pass --------------------------------------------------------------------

void HostServer::poll() {
  uint64_t now = clock_.now_us();
  accept(now);
  for (uint32_t i = 0; i < kSlots; i++)
    if (clients_[i].open) read_client(i, now);
  handshake_step(now);
  expire(now);
  bool watched = false;
  for (uint32_t i = 0; i < kSlots; i++) watched = watched || (clients_[i].open && clients_[i].log_on);
  ring_.set_watched(watched);  // status lines fill the ring only while someone reads it
  if (controller_ >= 0) {
    const Client& c = clients_[controller_];
    if (c.keepalive && now - c.last_rx_us > kKeepaliveUs) {
      logf(log_, LogLevel::Warn, "host: client %d silent for %u ms", (int)controller_,
           (unsigned)((now - c.last_rx_us) / 1000u));
      lose_control("keepalive timeout");
    }
  }
  if (bridge_) pump_bridge();
  relay_step(now);
  if (flasher_ != nullptr) {
    flasher_->poll();
    flash_status();
  }
  if (updater_ != nullptr) {
    updater_->poll();
    update_status();
  }
  streams(now);
  for (uint32_t i = 0; i < kSlots; i++)
    if (clients_[i].open) flush(i);
}

void HostServer::accept(uint64_t now) {
  for (;;) {
    int32_t slot = listener_.accept();
    if (slot < 0) return;
    Conn* conn = listener_.conn((uint32_t)slot);
    if ((uint32_t)slot >= kSlots || clients_[slot].open) {
      conn->close();
      stats_.refused++;
      continue;
    }
    Client& c = clients_[slot];
    mem_zero(&c, sizeof c);
    c.open = true;
    c.phase = Phase::Hello;
    c.conn = conn;
    c.opened_us = now;
    c.key = -1;
    c.rx.reset();
    c.last_rx_us = now;
    stats_.accepted++;
    logf(log_, LogLevel::Info, "host: client %d connected (%u open)", (int)slot, (unsigned)connections());
    evict();
  }
}

// More than kMaxClients open: close a connection that is not a client yet
// (with kMaxClients clients, that is the newest one): one whose refusal is
// being written first, then one still in its hello, then one further on;
// the oldest of the first kind there is.
void HostServer::evict() {
  auto rank = [](const Client& c) { return c.closing ? 0 : c.phase == Phase::Hello ? 1 : 2; };
  while (connections() > kMaxClients) {
    int32_t oldest = -1;
    for (uint32_t i = 0; i < kSlots; i++) {
      const Client& c = clients_[i];
      if (!c.open || c.phase == Phase::Open) continue;
      if (oldest < 0 || rank(c) < rank(clients_[oldest]) ||
          (rank(c) == rank(clients_[oldest]) && c.opened_us < clients_[oldest].opened_us))
        oldest = (int32_t)i;
    }
    if (oldest < 0) return;  // cannot be: at most kMaxClients are clients
    if (clients() >= kMaxClients) {
      stats_.refused++;
      drop((uint32_t)oldest, "closed: every slot has a client");
    } else {
      stats_.evicted++;
      drop((uint32_t)oldest, "closed: still in its handshake, and a newer connection needs the slot");
    }
  }
}

void HostServer::read_client(uint32_t i, uint64_t now) {
  Client& c = clients_[i];
  if (c.closing) return;  // its refusal is being written; nothing more is read
  if (c.phase == Phase::Hello) read_hello(i, now);
  else if (c.phase == Phase::Proving || c.phase == Phase::Open) read_records(i, now);
  // Keygen, Ee, Se: nothing is read until message 2 is out (the client waits for it).
}

void HostServer::drop(uint32_t i, const char* why) {
  Client& c = clients_[i];
  if (!c.open) return;
  c.conn->close();
  c.open = false;
  c.hs.wipe();
  c.send.clear();
  c.recv.clear();
  stats_.closed++;
  logf(log_, LogLevel::Info, "host: client %d %s", (int)i, why);
  if (controller_ == (int32_t)i) lose_control(why);
  if (flash_client_ == (int32_t)i) flash_client_ = -1;  // a flash runs on; its status has nowhere to go
  if (bench_client_ == (int32_t)i) bench_client_ = -1;  // a bench runs on to its end
  if (saver_ != nullptr) saver_->read_cancel(i);
  c.fetch_on = false;
  if (update_client_ == (int32_t)i) {
    if (updater_->receiving()) drop_update(why);
    update_client_ = -1;  // an update that is writing runs on
  }
}

// A posture the laptop asks for: the Mind's (stand, sit and rest the engine's moves; their transition is the
// engine's, the balance flag kept), else the body's own change.
bool HostServer::posture(uint8_t code, uint8_t ticks, uint8_t flags) {
  if (posture_hook_ != nullptr) {
    const char* name = kilo_posture_name(code);
    char lower[16];
    uint32_t n = 0;
    for (; name != nullptr && name[n] != 0 && n + 1 < sizeof lower; n++)
      lower[n] = (char)(name[n] >= 'A' && name[n] <= 'Z' ? name[n] - 'A' + 'a' : name[n]);
    lower[n] = 0;
    return posture_hook_->posture(lower, (flags & KILO_POSTURE_FLAGS_BALANCE) ? 1 : -1);
  }
  kilo_set_posture_t g = {0, code, ticks, flags};  // the link fills the epoch
  return link_.set_goal(KILO_MSG_SET_POSTURE, (const uint8_t*)&g, sizeof g);
}

void HostServer::lose_control(const char* why) {
  if (controller_ < 0) return;
  int32_t was = controller_;
  controller_ = -1;
  if (bridge_) close_bridge("the controller let go");
  if (receiving_) drop_image("the controller let go");
  if (updater_ != nullptr && updater_->receiving()) drop_update("the controller let go");
  stats_.control_lost++;
  // A client's hold ends with REST (the engine's move there).
  bool ok = posture(KILO_POSTURE_REST, 0, 0);
  logf(log_, LogLevel::Info, "host: client %d gave up control (%s): %s", (int)was, why,
       ok ? "REST latched" : "REST refused by the link");
}

void HostServer::close_bridge(const char* why) {
  if (!bridge_) return;
  bridge_ = false;
  // The laptop spoke to the body with its own seqs and session: start over,
  // as after a reopened port (HELLO_REQ, goals resent once the body is heard).
  link_.disconnect();
  link_.connect();
  logf(log_, LogLevel::Info, "host: bridge closed (%s); link resumed", why);
}

// ---- requests -------------------------------------------------------------------

void HostServer::handle(uint32_t i, const HostFrame& f, uint64_t now) {
  Client& c = clients_[i];
  c.last_rx_us = now;
  uint8_t kind = kilo_host_msg_kind(f.type);
  uint8_t len_st = kilo_host_payload_len_check(f.type, f.len);
  bool command = kind == KILO_KIND_COMMAND;
  if (len_st == KILO_LEN_UNKNOWN_TYPE || (kind != KILO_KIND_COMMAND && kind != KILO_KIND_STREAM) ||
      f.type >= 0x80) {
    result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_UNKNOWN_TYPE, "unknown type");
    return;
  }
  if (len_st != KILO_LEN_OK) {
    result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BAD_LEN, "bad payload length");
    return;
  }
  if (command) stats_.requests++;
  bool is_controller = controller_ == (int32_t)i;
  const uint8_t* p = f.payload;
  switch (f.type) {
    case KILO_HOST_MSG_STATUS_REQ: {
      kilo_host_status_t s;
      mem_zero(&s, sizeof s);
      const BodyState& b = link_.state();
      s.host_version = KILO_HOST_VERSION;
      s.mind_build = mind_build_;
      s.uptime_ms = (uint32_t)((now - start_us_) / 1000u);
      s.state = state_flags(now);
      s.controller = controller_ < 0 ? KILO_HOST_CONTROLLER_NONE
                     : is_controller  ? KILO_HOST_CONTROLLER_YOU
                                      : KILO_HOST_CONTROLLER_OTHER;
      s.clients = (uint8_t)clients();
      s.proto_ok = b.proto_ok;
      s.telemetry_age_ms = telemetry_age_ms(now);
      s.reboots = b.reboots;
      s.telemetry_count = b.telemetry_count;
      s.event_count = b.event_count;
      if (b.has_event) s.last_event = b.last_event;
      if (b.has_hello) s.hello = b.hello;
      fill_link_stats(s.link);
      if (b.has_telemetry) s.telemetry = b.telemetry;
      reply(i, f.seq, &s, sizeof s, KILO_HOST_MSG_STATUS);
      return;
    }
    case KILO_HOST_MSG_CONTROL: {
      uint8_t take = p[0], keepalive = p[1];
      if (take > 1 || keepalive > 1) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BAD_ARG, "take, keepalive: 0 or 1");
      if (take == 0) {
        if (!is_controller) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_NOT_CONTROLLER, "not the controller");
        lose_control("released");
        return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_OK, "released: REST");
      }
      if (controller_ >= 0 && !is_controller)
        return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BUSY, "another client has control");
      if (!is_controller) logf(log_, LogLevel::Info, "host: client %d has control%s", (int)i, keepalive ? " (keepalive)" : "");
      controller_ = (int32_t)i;
      c.keepalive = keepalive != 0;
      return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_OK);
    }
    case KILO_HOST_MSG_KEEPALIVE:
      return;
    case KILO_HOST_MSG_POSTURE: {
      kilo_host_posture_t q;
      mem_copy(&q, p, sizeof q);
      if (!is_controller) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_NOT_CONTROLLER, "take control first");
      if (bridge_) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BRIDGED, "the bridge is open");
      if (flashing()) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_FLASHING, "the body is being flashed");
      if (updating()) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_UPDATING, "the kernel is being updated");
      if (q.posture > KILO_POSTURE_ZERO) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BAD_ARG, "no such posture");
      if (!link_.connected() || link_.state().proto_ok == 0)
        return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_NO_BODY, "no body to drive");
      if (!posture(q.posture, q.transition_ticks, q.flags))
        return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_NO_BODY, "the link refused the goal");
      logf(log_, LogLevel::Info, "host: client %d: posture %u", (int)i, (unsigned)q.posture);
      return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_OK);
    }
    case KILO_HOST_MSG_PARAM_GET:
      return param_get(i, f.seq, p);
    case KILO_HOST_MSG_PARAM_SET:
      return param_set(i, f.seq, p);

    case KILO_HOST_MSG_REBOOT:
      return reboot(i, f.seq);
    case KILO_HOST_MSG_TELEM_SUB: {
      uint8_t hz = p[0];
      if (hz > KILO_HOST_TELEM_MAX_HZ) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BAD_ARG, "hz: 0..50");
      c.telem_period_us = hz == 0 ? 0u : 1000000u / hz;
      c.telem_next_us = now;
      return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_OK);
    }
    case KILO_HOST_MSG_LOG_SUB: {
      uint8_t enable = p[0], tail = p[1], min_level = p[2];
      if (enable > 1 || min_level > KILO_LOG_LEVEL_ERROR)
        return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BAD_ARG, "enable 0..1, min_level 0..3");
      c.log_on = enable != 0;
      c.log_min = min_level;
      uint32_t next = ring_.next_seq(), kept = next - ring_.first_seq();
      c.log_seq = tail == 255 || tail >= kept ? ring_.first_seq() : next - tail;  // 255: all the history kept
      c.log_status = ring_.status_next();  // status lines: live only
      return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_OK);
    }
    case KILO_HOST_MSG_BRIDGE_OPEN:
      if (!is_controller) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_NOT_CONTROLLER, "take control first");
      if (!link_.connected()) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_NO_BODY, "the UART is closed");
      if (flashing()) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_FLASHING, "the body is being flashed");
      if (updating()) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_UPDATING, "the kernel is being updated");
      if (receiving_) drop_image("the bridge opened");
      if (updater_ != nullptr && updater_->receiving()) drop_update("the bridge opened");
      if (!bridge_) {
        bridge_ = true;
        logf(log_, LogLevel::Info, "host: bridge open for client %d: link paused", (int)i);
      }
      return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_OK);
    case KILO_HOST_MSG_BRIDGE_TX: {
      if (!bridge_ || !is_controller) return;  // a stream: never answered
      int32_t w = serial_.write(p, f.len);
      if (w < 0) {
        close_bridge("UART write failed");  // the link's next poll() finds the failure and disconnects
        return;
      }
      stats_.bridge_tx_bytes += (uint32_t)w;
      stats_.bridge_tx_short += f.len - (uint32_t)w;
      return;
    }
    case KILO_HOST_MSG_BRIDGE_CLOSE:
      if (!is_controller) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_NOT_CONTROLLER, "take control first");
      if (!bridge_) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_NOT_BRIDGED, "no bridge open");
      close_bridge("BRIDGE_CLOSE");
      return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_OK);
    case KILO_HOST_MSG_FLASH_BEGIN:
      return flash_begin(i, f.seq, p);
    case KILO_HOST_MSG_FLASH_DATA: {
      // A stream: never answered. An error sticks in the image until COMMIT reports it.
      if (!receiving_ || flash_client_ != (int32_t)i) return;
      uint32_t offset;
      mem_copy(&offset, p, sizeof offset);
      if (image_->write(offset, p + 4, f.len - 4u) == KILO_FLASH_ERROR_NONE) stats_.flash_bytes_rx += f.len - 4u;
      return;
    }
    case KILO_HOST_MSG_FLASH_COMMIT:
      return flash_commit(i, f.seq);
    case KILO_HOST_MSG_FLASH_ROLLBACK:
      return flash_rollback(i, f.seq, p);
    case KILO_HOST_MSG_UPDATE_BEGIN:
      return update_begin(i, f.seq, p);
    case KILO_HOST_MSG_UPDATE_DATA: {
      // A stream: never answered. An error sticks in the updater until COMMIT reports it.
      if (updater_ == nullptr || !updater_->receiving() || update_client_ != (int32_t)i) return;
      uint32_t offset;
      mem_copy(&offset, p, sizeof offset);
      if (updater_->write(offset, p + 4, f.len - 4u) == KILO_UPDATE_ERROR_NONE) stats_.update_bytes_rx += f.len - 4u;
      return;
    }
    case KILO_HOST_MSG_UPDATE_COMMIT:
      return update_commit(i, f.seq);
    case KILO_HOST_MSG_WALK_LIST:
      return walk_list(i, f.seq, p, now);
    case KILO_HOST_MSG_WALK_FETCH:
      return walk_fetch(i, f.seq, p);
    case KILO_HOST_MSG_REC_STATUS_REQ:
      return rec_status(i, f.seq, now);
    case KILO_HOST_MSG_REC_FETCH:
      return rec_fetch(i, f.seq, p, now);
    case KILO_HOST_MSG_METRICS_REQ:
      return metrics(i, f.seq, p);
    case KILO_HOST_MSG_REC_BENCH:
      return rec_bench(i, f.seq, p);
    case KILO_HOST_MSG_REC_SAVE:
      return rec_save(i, f.seq, p);
    case KILO_HOST_MSG_REC_DELETE:
      return rec_delete(i, f.seq, p);
    case KILO_HOST_MSG_CAL:
      return cal_request(i, f.seq, p);
    case KILO_HOST_MSG_GUARD: {
      if (guard_ == nullptr) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_UNSUPPORTED, "no distance guard");
      if (p[0] > 2) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BAD_ARG, "mode: 0 off, 1 on, 2 ask");
      if (p[0] < 2) {
        if ((p[0] == 1) != guard_->enabled())
          logf(log_, LogLevel::Info, "host: client %d: distance guard %s", (int)i, p[0] ? "on" : "off");
        guard_->set_enabled(p[0] == 1);
      }
      kilo_host_guard_status_t st;
      guard_->fill(st);
      reply(i, f.seq, &st, sizeof st, KILO_HOST_MSG_GUARD_STATUS);
      return;
    }
    case KILO_HOST_MSG_SOUND:
      return sound_request(i, f);
    case KILO_HOST_MSG_SOUND_LIST:
      return sound_list(i, f.seq, p[0]);
    case KILO_HOST_MSG_TRICK: {
      if (tricks_ == nullptr) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_UNSUPPORTED, "no tricks");
      char name[16];
      uint32_t n = f.len < sizeof name ? f.len : (uint32_t)sizeof name - 1u;
      mem_copy(name, p, n);
      name[n] = '\0';
      logf(log_, LogLevel::Info, "host: client %d: trick %s", (int)i, name);
      const char* why = tricks_->laptop_trick(name);
      if (why == nullptr) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_OK, "asked");
      bool bad = why[0] == 'n' && why[1] == 'o' && why[2] == ' ';  // "no such trick"
      return result(i, f.seq, f.type, bad ? KILO_HOST_RESULT_CODE_BAD_ARG : KILO_HOST_RESULT_CODE_BUSY, why);
    }
    default:
      return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_UNSUPPORTED, kilo_host_msg_name(f.type));
  }
}

// ---- Kilo's sounds --------------------------------------------------------------------------

void HostServer::sound_request(uint32_t i, const HostFrame& f) {
  if (sound_ == nullptr) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_UNSUPPORTED, "no sound player");
  const uint8_t* p = f.payload;
  uint8_t op = p[0], volume = p[1];
  if (op > KILO_SOUND_OP_VOLUME) return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BAD_ARG, "op: 0..4");
  if (op == KILO_SOUND_OP_VOLUME && volume > 100)
    return result(i, f.seq, f.type, KILO_HOST_RESULT_CODE_BAD_ARG, "volume: 0..100");
  uint8_t r = KILO_SOUND_RESULT_OK;
  switch (op) {
    case KILO_SOUND_OP_PLAY: {
      char name[sound::kNameMax + 1];
      uint32_t n = f.len > 2 ? f.len - 2u : 0u;
      if (n > sound::kNameMax) n = sound::kNameMax;
      mem_copy(name, p + 2, n);
      name[n] = '\0';
      char why[16];
      format(why, sizeof why, "host:%d", (int)i);
      r = sound_->request(name, why);
      break;
    }
    case KILO_SOUND_OP_ON:
    case KILO_SOUND_OP_OFF:
      if ((op == KILO_SOUND_OP_ON) != sound_->enabled())
        logf(log_, LogLevel::Info, "host: client %d: sound %s", (int)i, op == KILO_SOUND_OP_ON ? "on" : "off");
      sound_->set_enabled(op == KILO_SOUND_OP_ON);
      break;
    case KILO_SOUND_OP_VOLUME:
      if (volume != sound_->volume())
        logf(log_, LogLevel::Info, "host: client %d: sound volume %u", (int)i, (unsigned)volume);
      sound_->set_volume(volume);
      break;
    default:
      break;
  }
  kilo_host_sound_status_t st;
  sound_->fill(st, r);
  uint32_t len = KILO_HOST_SOUND_STATUS_MIN_LEN;
  const sound::Sound* last = sound_->last();
  for (uint32_t k = 0; last != nullptr && last->name[k] != '\0' && k < sizeof st.last; k++, len++) st.last[k] = (uint8_t)last->name[k];
  reply(i, f.seq, &st, len, KILO_HOST_MSG_SOUND_STATUS);
}

void HostServer::sound_list(uint32_t i, uint8_t seq, uint8_t index) {
  if (sound_ == nullptr) return result(i, seq, KILO_HOST_MSG_SOUND_LIST, KILO_HOST_RESULT_CODE_UNSUPPORTED, "no sound player");
  kilo_host_sound_info_t s;
  mem_zero(&s, sizeof s);
  uint32_t n = sound_->count();
  s.index = index;
  s.count = (uint8_t)(n > 255 ? 255 : n);
  uint32_t len = KILO_HOST_SOUND_INFO_MIN_LEN;
  if (index < n) {
    const sound::Sound& d = sound_->sound(index);
    s.rate = (uint16_t)d.rate;
    s.samples = d.samples;
    for (uint32_t k = 0; d.name[k] != '\0' && k < sizeof s.name; k++, len++) s.name[k] = (uint8_t)d.name[k];
  }
  reply(i, seq, &s, len, KILO_HOST_MSG_SOUND_INFO);
}

// ---- reboot -------------------------------------------------------------------------

// REST to the body (as when the controller lets go), OK to the client, sent
// now, then the flag the platform polls. A flash is not cut off: the body
// would be left half written.
void HostServer::reboot(uint32_t i, uint8_t seq) {
  const uint8_t type = KILO_HOST_MSG_REBOOT;
  if (controller_ != (int32_t)i) return result(i, seq, type, KILO_HOST_RESULT_CODE_NOT_CONTROLLER, "take control first");
  if (flashing()) return result(i, seq, type, KILO_HOST_RESULT_CODE_FLASHING, "the body is being flashed");
  if (updating()) return result(i, seq, type, KILO_HOST_RESULT_CODE_UPDATING, "the kernel is being updated");
  if (bridge_) close_bridge("REBOOT");
  if (receiving_) drop_image("REBOOT");
  if (updater_ != nullptr && updater_->receiving()) drop_update("REBOOT");
  bool rest = false;
  if (link_.connected()) {
    kilo_set_posture_t g = {0, KILO_POSTURE_REST, 0, 0};  // the link fills the epoch
    rest = link_.set_goal(KILO_MSG_SET_POSTURE, (const uint8_t*)&g, sizeof g);
  }
  logf(log_, LogLevel::Warn, "host: client %d asked for a reboot (%s)", (int)i,
       rest ? "REST latched" : "no link: no REST");
  result(i, seq, type, KILO_HOST_RESULT_CODE_OK, "rebooting");
  flush(i, true);  // the OK leaves now: kilo-mind-host exits at once
  reboot_ = true;
}

// ---- flash --------------------------------------------------------------------------

const HostServer::Busy HostServer::kFlashBusy = {"no flasher on this mind", "a flash is running",
                                                "the last image is not on SD yet", "the kernel is being updated",
                                                "the kernel is being updated"};
const HostServer::Busy HostServer::kRollbackBusy = {"no card to keep images on (kilo-mind-host: --card DIR)",
                                                   "a flash is running", "the last image is not on SD yet",
                                                   "the kernel is being updated", "the kernel is being updated"};
const HostServer::Busy HostServer::kUpdateBusy = {"no kernel store (kilo-mind-host: --card DIR)",
                                                 "the body is being flashed", "the body image is not on SD yet",
                                                 "an update is being written", "rebooting"};

// The checks FLASH_* and UPDATE_* share, in this order: the mind has the
// part (have), this client is the controller, then those in checks. The
// first that fails is answered, with its text from b: true, the caller stops.
bool HostServer::refused(uint32_t i, uint8_t seq, uint8_t type, bool have, unsigned checks, const Busy& b) {
  uint8_t code = KILO_HOST_RESULT_CODE_OK;
  const char* why = nullptr;
  if (!have) {
    code = KILO_HOST_RESULT_CODE_UNSUPPORTED, why = b.unsupported;
  } else if (controller_ != (int32_t)i) {
    code = KILO_HOST_RESULT_CODE_NOT_CONTROLLER, why = "take control first";
  } else if ((checks & kNoBridge) && bridge_) {
    code = KILO_HOST_RESULT_CODE_BRIDGED, why = "the bridge is open";
  } else if ((checks & kNoFlash) && flashing()) {
    code = KILO_HOST_RESULT_CODE_FLASHING, why = b.flashing;
  } else if ((checks & kNoPersist) && keeper_ != nullptr && keeper_->pending()) {
    // The last good image is still to be written to SD: the kept images change then.
    code = KILO_HOST_RESULT_CODE_FLASHING, why = b.persist;
  } else if ((checks & kNoUpdate) && updating()) {
    code = KILO_HOST_RESULT_CODE_UPDATING, why = b.updating;
  } else if ((checks & kNoReboot) && reboot_) {
    code = KILO_HOST_RESULT_CODE_UPDATING, why = b.rebooting;
  }
  if (why == nullptr) return false;
  result(i, seq, type, code, why);
  return true;
}

void HostServer::flash_begin(uint32_t i, uint8_t seq, const uint8_t* p) {
  const uint8_t type = KILO_HOST_MSG_FLASH_BEGIN;
  if (refused(i, seq, type, flasher_ != nullptr, kNoBridge | kNoFlash | kNoPersist | kNoUpdate | kNoReboot, kFlashBusy))
    return;
  if (updater_ != nullptr && updater_->receiving()) drop_update("a body image began");
  kilo_host_flash_begin_t b;
  mem_copy(&b, p, sizeof b);
  if ((b.flags & KILO_FLASH_FLAGS_PERSIST) && keeper_ == nullptr)
    return result(i, seq, type, KILO_HOST_RESULT_CODE_UNSUPPORTED, "PERSIST: no card (kilo-mind-host: --card DIR)");
  receiving_ = false;
  uint8_t e = image_->begin(Manifest{b.build, b.image_size, b.crc32});
  if (e != KILO_FLASH_ERROR_NONE) {
    char why[48];
    format(why, sizeof why, "%s (size %u, max %u)", flash_error_name(e), (unsigned)b.image_size,
           (unsigned)FlashImage::kMaxSize);
    return result(i, seq, type, KILO_HOST_RESULT_CODE_IMAGE_BAD, why);
  }
  receiving_ = true;
  persist_ = (b.flags & KILO_FLASH_FLAGS_PERSIST) != 0;
  flash_client_ = (int32_t)i;
  logf(log_, LogLevel::Info, "host: client %d sends a body image: build %08x, %u bytes, crc32 %08x%s", (int)i,
       (unsigned)b.build, (unsigned)b.image_size, (unsigned)b.crc32, persist_ ? ", persist" : "");
  result(i, seq, type, KILO_HOST_RESULT_CODE_OK);
}

void HostServer::flash_commit(uint32_t i, uint8_t seq) {
  const uint8_t type = KILO_HOST_MSG_FLASH_COMMIT;
  if (refused(i, seq, type, flasher_ != nullptr, kNoFlash | kNoUpdate | kNoReboot, kFlashBusy)) return;
  if (!receiving_ || flash_client_ != (int32_t)i)
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BAD_ARG, "no FLASH_BEGIN from this client");
  char busy[64];
  if (const char* why = flash_refusal(busy, sizeof busy)) {
    logf(log_, LogLevel::Warn, "host: client %d: flash refused: %s", (int)i, why);
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BUSY, why);
  }
  receiving_ = false;
  uint32_t got = image_->received(), crc = image_->crc();
  Manifest m = image_->manifest();  // finish() clears a bad image
  uint8_t e = image_->finish();
  if (e != KILO_FLASH_ERROR_NONE) {
    logf(log_, LogLevel::Warn, "host: body image refused: %s (%u of %u bytes, crc32 %08x, manifest %08x)",
         flash_error_name(e), (unsigned)got, (unsigned)m.size, (unsigned)crc, (unsigned)m.crc32);
    // FLASH_STATUS FAILED first, so the client has the error when RESULT arrives.
    kilo_host_flash_status_t st;
    mem_zero(&st, sizeof st);
    st.phase = KILO_FLASH_PHASE_FAILED;
    st.error = e;
    st.received = got;
    push(i, KILO_HOST_MSG_FLASH_STATUS, &st, sizeof st);
    char why[56];
    format(why, sizeof why, "%s: %u bytes, crc32 %08x", flash_error_name(e), (unsigned)got, (unsigned)crc);
    return result(i, seq, type, KILO_HOST_RESULT_CODE_IMAGE_BAD, why);
  }
  if (!flasher_->start(*image_, persist_)) return result(i, seq, type, KILO_HOST_RESULT_CODE_FLASHING, "a flash is running");
  logf(log_, LogLevel::Info, "host: client %d: flashing the body (link paused)", (int)i);
  result(i, seq, type, KILO_HOST_RESULT_CODE_OK);
  flash_status();  // RESETTING, right behind the RESULT
}

// The battery under the flash mark (the boot flash check's rule: a flash, or a kernel written to the card,
// wants margin above the body's LOW trip; no reading, as on USB power, is no refusal), or a walk or trick
// running (the ChangeGate). FLASH_COMMIT, FLASH_ROLLBACK, UPDATE_BEGIN and UPDATE_COMMIT ask it.
const char* HostServer::flash_refusal(char* why, uint32_t n) {
  const BodyState& s = link_.state();
  if (s.has_telemetry && !(s.telemetry.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY) && s.telemetry.batt_mv > 0 &&
      s.telemetry.batt_mv < KILO_BATTERY_FLASH_MIN_MV) {
    format(why, n, "the battery reads %u mV, under %u mV: charge it first", (unsigned)s.telemetry.batt_mv,
           (unsigned)KILO_BATTERY_FLASH_MIN_MV);
    return why;
  }
  return change_gate_ != nullptr ? change_gate_->change_refusal() : nullptr;
}

// FLASH_ROLLBACK: go 0 tells what the card keeps; go 1 flashes the fallback through the flasher, as COMMIT does.
void HostServer::flash_rollback(uint32_t i, uint8_t seq, const uint8_t* p) {
  const uint8_t type = KILO_HOST_MSG_FLASH_ROLLBACK;
  uint8_t go = p[0];
  if (go > 1) return result(i, seq, type, KILO_HOST_RESULT_CODE_BAD_ARG, "go: 0 ask, 1 flash the fallback");
  if (keeper_ == nullptr) return result(i, seq, type, KILO_HOST_RESULT_CODE_UNSUPPORTED, kRollbackBusy.unsupported);
  if (go == 1 && refused(i, seq, type, flasher_ != nullptr, kNoBridge | kNoFlash | kNoPersist | kNoUpdate | kNoReboot,
                         kRollbackBusy))
    return;
  keeper_->ensure();
  kilo_host_flash_kept_t k = {keeper_->good().m.build, keeper_->good().m.size, keeper_->fallback().m.build,
                              keeper_->fallback().m.size};
  if (go == 0) return reply(i, seq, &k, sizeof k, KILO_HOST_MSG_FLASH_KEPT);
  char busy[64];
  if (const char* why = flash_refusal(busy, sizeof busy)) {
    logf(log_, LogLevel::Warn, "host: client %d: rollback refused: %s", (int)i, why);
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BUSY, why);
  }
  if (!keeper_->fallback().ok()) {
    logf(log_, LogLevel::Warn, "host: rollback refused: no fallback image on the card");
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BAD_ARG, "no fallback image on the card");
  }
  if (receiving_) drop_image("a rollback began");
  if (updater_ != nullptr && updater_->receiving()) drop_update("a rollback began");
  if (const char* why = keeper_->load_fallback(*image_)) {
    logf(log_, LogLevel::Warn, "host: rollback refused: %s", why);
    return result(i, seq, type, KILO_HOST_RESULT_CODE_IMAGE_BAD, why);
  }
  if (!flasher_->start(*image_, true)) return result(i, seq, type, KILO_HOST_RESULT_CODE_FLASHING, "a flash is running");
  flash_client_ = (int32_t)i;
  logf(log_, LogLevel::Info, "host: client %d: rollback to the fallback, build %08x (the body ran %08x; link paused)",
       (int)i, (unsigned)k.fallback_build, (unsigned)k.good_build);
  reply(i, seq, &k, sizeof k, KILO_HOST_MSG_FLASH_KEPT);
  flash_status();  // RESETTING, right behind the answer
}

void HostServer::drop_image(const char* why) {
  receiving_ = false;
  image_->clear();
  logf(log_, LogLevel::Info, "host: body image dropped (%s)", why);
}

// A job's status (FLASH_STATUS, UPDATE_STATUS) to its client after the
// job's status moved: true when that is dealt with (sent, or no client to
// send it to). A full ring skips a progress update; the last one (last:
// DONE, FAILED) waits for room: false, try again next pass.
bool HostServer::send_status(int32_t client, uint8_t type, const void* st, uint32_t len, bool last, uint32_t& sent) {
  if (client < 0 || !clients_[client].open) return true;
  if (push((uint32_t)client, type, st, len)) {
    sent++;
    return true;
  }
  return !last;
}

// FLASH_STATUS to the flash's client when the flasher's status moved.
void HostServer::flash_status() {
  if (flasher_->changes() == flash_sent_) return;
  const Flasher::Status& f = flasher_->status();
  kilo_host_flash_status_t st;
  st.phase = f.phase;
  st.error = f.error;
  st.attempt = f.attempt;
  st.stk_cmd = f.stk_cmd;
  st.page = f.page;
  st.pages = f.pages;
  st.received = image_->received();
  st.build = f.build;
  st.fw_build = f.fw_build;
  st.reset_cause = f.reset_cause;
  bool last = f.phase == KILO_FLASH_PHASE_DONE || f.phase == KILO_FLASH_PHASE_FAILED;
  if (send_status(flash_client_, KILO_HOST_MSG_FLASH_STATUS, &st, sizeof st, last, stats_.flash_status_sent))
    flash_sent_ = flasher_->changes();
}

// ---- kernel update -------------------------------------------------------------------

void HostServer::update_begin(uint32_t i, uint8_t seq, const uint8_t* p) {
  const uint8_t type = KILO_HOST_MSG_UPDATE_BEGIN;
  if (refused(i, seq, type, updater_ != nullptr, kNoBridge | kNoFlash | kNoPersist | kNoUpdate | kNoReboot, kUpdateBusy))
    return;
  char busy[64];
  if (const char* why = flash_refusal(busy, sizeof busy)) {
    logf(log_, LogLevel::Warn, "host: client %d: kernel update refused: %s", (int)i, why);
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BUSY, why);
  }
  if (receiving_) drop_image("a kernel update began");
  kilo_host_update_begin_t b;
  mem_copy(&b, p, sizeof b);
  update_client_ = -1;
  uint8_t e = updater_->begin(b.image_size, b.crc32, b.flags);
  update_sent_ = updater_->changes();  // a refused BEGIN has its RESULT; no status
  if (e != KILO_UPDATE_ERROR_NONE) {
    char why[48];
    format(why, sizeof why, "%s (size %u, max %u)", update_error_name(e), (unsigned)b.image_size,
           (unsigned)updater_->capacity());
    return result(i, seq, type, KILO_HOST_RESULT_CODE_IMAGE_BAD, why);
  }
  update_client_ = (int32_t)i;
  logf(log_, LogLevel::Info, "host: client %d sends a kernel image: %u bytes, crc32 %08x%s", (int)i,
       (unsigned)b.image_size, (unsigned)b.crc32, (b.flags & KILO_UPDATE_FLAGS_FORCE) ? ", force" : "");
  result(i, seq, type, KILO_HOST_RESULT_CODE_OK);
}

void HostServer::update_commit(uint32_t i, uint8_t seq) {
  const uint8_t type = KILO_HOST_MSG_UPDATE_COMMIT;
  if (refused(i, seq, type, updater_ != nullptr, kNoUpdate, kUpdateBusy)) return;
  if (!updater_->receiving() || update_client_ != (int32_t)i)
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BAD_ARG, "no UPDATE_BEGIN from this client");
  char busy[64];
  if (const char* why = flash_refusal(busy, sizeof busy)) {  // the image stays: COMMIT again later
    logf(log_, LogLevel::Warn, "host: client %d: kernel update refused: %s", (int)i, why);
    return result(i, seq, type, KILO_HOST_RESULT_CODE_BUSY, why);
  }
  uint8_t e = updater_->commit();
  if (e != KILO_UPDATE_ERROR_NONE) {
    update_status();  // UPDATE_STATUS FAILED first, so the client has the error when RESULT arrives
    char why[60];
    if (e == KILO_UPDATE_ERROR_NOT_A_KERNEL)
      format(why, sizeof why, "NOT_A_KERNEL: no %s (force installs it)", KILO_HOST_UPDATE_MARKER);
    else
      format(why, sizeof why, "%s: %u bytes, crc32 %08x", update_error_name(e),
             (unsigned)updater_->status().received, (unsigned)updater_->status().crc32);
    return result(i, seq, type, KILO_HOST_RESULT_CODE_IMAGE_BAD, why);
  }
  logf(log_, LogLevel::Info, "host: client %d: updating the kernel on the SD card (link paused)", (int)i);
  result(i, seq, type, KILO_HOST_RESULT_CODE_OK);
  update_status();  // CHECKING (passed), right behind the RESULT
}

void HostServer::drop_update(const char* why) {
  updater_->drop();
  update_sent_ = updater_->changes();
  logf(log_, LogLevel::Info, "host: kernel image dropped (%s)", why);
}

// UPDATE_STATUS to the update's client when the updater's status moved,
// then on DONE the reboot.
void HostServer::update_status() {
  if (updater_->changes() != update_sent_) {
    const KernelUpdater::Status& u = updater_->status();
    kilo_host_update_status_t st;
    st.phase = u.phase;
    st.error = u.error;
    st.received = u.received;
    st.image_size = u.size;
    st.done = u.done;
    st.crc32 = u.crc32;
    st.card_crc32 = u.card_crc32;
    bool last = u.phase == KILO_UPDATE_PHASE_DONE || u.phase == KILO_UPDATE_PHASE_FAILED;
    if (!send_status(update_client_, KILO_HOST_MSG_UPDATE_STATUS, &st, sizeof st, last, stats_.update_status_sent))
      return;
    update_sent_ = updater_->changes();
  }
  if (updater_->status().phase == KILO_UPDATE_PHASE_DONE && !reboot_) update_reboot();
}

// The new kernel is on the card: what REBOOT does. REST to the body (the
// link runs again from this pass), the DONE status written out, then the
// flag the platform polls.
void HostServer::update_reboot() {
  bool rest = false;
  if (link_.connected()) {
    kilo_set_posture_t g = {0, KILO_POSTURE_REST, 0, 0};  // the link fills the epoch
    rest = link_.set_goal(KILO_MSG_SET_POSTURE, (const uint8_t*)&g, sizeof g);
  }
  logf(log_, LogLevel::Warn, "host: kernel updated on the SD card: rebooting into it (%s)",
       rest ? "REST latched" : "no link: no REST");
  if (update_client_ >= 0) flush((uint32_t)update_client_, true);
  reboot_ = true;
}

// ---- streams --------------------------------------------------------------------

void HostServer::pump_bridge() {
  if (controller_ < 0) return;
  uint32_t i = (uint32_t)controller_;
  for (;;) {
    uint32_t space = room(i);
    if (space <= kHostOverhead) return;  // the controller's ring is full: leave the bytes in the UART
    uint32_t n = space - kHostOverhead;
    if (n > KILO_HOST_BRIDGE_CHUNK_MAX) n = KILO_HOST_BRIDGE_CHUNK_MAX;
    uint8_t buf[KILO_HOST_BRIDGE_CHUNK_MAX];
    int32_t got = serial_.read(buf, n);
    if (got < 0) {
      close_bridge("UART read failed");  // the link's next poll() finds the failure and disconnects
      return;
    }
    if (got == 0) return;
    stats_.bridge_rx_bytes += (uint32_t)got;
    Client& c = clients_[i];
    enqueue(i, KILO_HOST_MSG_BRIDGE_RX, c.out_seq++, buf, (uint32_t)got);
  }
}

void HostServer::streams(uint64_t now) {
  for (uint32_t i = 0; i < kSlots; i++) {
    Client& c = clients_[i];
    if (!c.open || c.phase != Phase::Open) continue;
    if (c.telem_period_us != 0 && now >= c.telem_next_us) {
      c.telem_next_us += c.telem_period_us;
      if (c.telem_next_us <= now) c.telem_next_us = now + c.telem_period_us;  // fell behind: no burst
      kilo_host_telem_t t;
      mem_zero(&t, sizeof t);
      const BodyState& b = link_.state();
      t.uptime_ms = (uint32_t)((now - start_us_) / 1000u);
      t.state = state_flags(now);
      t.telemetry_age_ms = telemetry_age_ms(now);
      t.telemetry_count = b.telemetry_count;
      t.event_count = b.event_count;
      if (b.has_event) t.last_event = b.last_event;
      fill_link_stats(t.link);
      if (b.has_telemetry) t.telemetry = b.telemetry;
      if (push(i, KILO_HOST_MSG_TELEM, &t, sizeof t)) {
        stats_.telem_sent++;
      } else {
        stats_.telem_skipped++;
      }
    }
    if (c.fetch_on && rec_ != nullptr) pump_fetch(i);
    if (c.log_on) pump_log(i);
  }
}

// History lines and status lines, oldest first by time, as far as the ring has room.
void HostServer::pump_log(uint32_t i) {
  Client& c = clients_[i];
  for (;;) {
    if (c.log_seq < ring_.first_seq()) c.log_seq = ring_.first_seq();  // overwritten: the seq gap tells
    if (c.log_status < ring_.status_first()) c.log_status = ring_.status_first();
    const LogEntry* h = ring_.get(c.log_seq);
    const LogEntry* s = ring_.status_get(c.log_status);
    bool status = s != nullptr && (h == nullptr || s->t_ms < h->t_ms);
    const LogEntry* e = status ? s : h;
    if (e == nullptr) return;  // caught up
    if ((uint8_t)e->level >= c.log_min) {
      kilo_host_log_line_t l;
      l.seq = e->seq;
      l.t_ms = e->t_ms;
      l.level = (uint8_t)e->level;
      mem_copy(l.text, e->text, e->len);
      if (!push(i, KILO_HOST_MSG_LOG_LINE, &l, KILO_HOST_LOG_LINE_MIN_LEN + e->len)) return;
      stats_.log_sent++;
    }
    if (status) c.log_status++;
    else c.log_seq++;
  }
}

// ---- sending --------------------------------------------------------------------

bool HostServer::enqueue(uint32_t i, uint8_t type, uint8_t seq, const void* payload, uint32_t len) {
  Client& c = clients_[i];
  if (!c.open || c.phase != Phase::Open || room(i) < len + kHostOverhead) return false;
  uint8_t frame[KILO_HOST_MAX_FRAME];
  uint32_t n = host_frame_encode(type, seq, (const uint8_t*)payload, len, frame);
  if (n == 0) return false;
  uint32_t tail = (c.tx_head + c.tx_len) % kTxBytes;
  uint32_t first = kTxBytes - tail < n ? kTxBytes - tail : n;
  mem_copy(c.tx + tail, frame, first);
  mem_copy(c.tx, frame + first, n - first);
  c.tx_len += n;
  return true;
}

bool HostServer::push(uint32_t i, uint8_t type, const void* payload, uint32_t len) {
  if (!enqueue(i, type, clients_[i].out_seq, payload, len)) return false;
  clients_[i].out_seq++;
  return true;
}

void HostServer::reply(uint32_t i, uint8_t seq, const void* payload, uint32_t len, uint8_t type) {
  if (!enqueue(i, type, seq, payload, len)) drop(i, "too slow: its replies do not fit");
}

void HostServer::result(uint32_t i, uint8_t seq, uint8_t request, uint8_t code, const char* text) {
  uint8_t buf[KILO_HOST_RESULT_MAX_LEN];
  buf[0] = request;
  buf[1] = code;
  uint32_t n = 0;
  while (text[n] != '\0' && n < kResultTextMax) {
    buf[2 + n] = (uint8_t)text[n];
    n++;
  }
  reply(i, seq, buf, 2 + n, KILO_HOST_MSG_RESULT);
}

// What is sealed (c.out: the clear answer, then records) goes to the
// connection; then the queued frames are sealed, a record at a time. A
// partly written record stays in c.out for the next pass.
void HostServer::flush(uint32_t i, bool all) {
  Client& c = clients_[i];
  for (uint32_t sealed = 0; c.open;) {
    while (c.out_len > 0) {
      int32_t w = c.conn->write(c.out + c.out_head, c.out_len);
      if (w < 0) {
        drop(i, "write failed");
        return;
      }
      if (w == 0) return;
      c.out_head += (uint32_t)w;
      c.out_len -= (uint32_t)w;
    }
    c.out_head = 0;
    if (c.closing) {
      drop(i, c.closing_why);
      return;
    }
    if (c.phase != Phase::Open || c.tx_len == 0) return;
    if (!all && sealed == kRecordsPerFlush) return;  // bounded work per pass; the rest next pass
    if (!seal(i)) return;
    sealed++;
  }
}

// ---- state ----------------------------------------------------------------------

uint8_t HostServer::state_flags(uint64_t now) const {
  const BodyState& b = link_.state();
  uint8_t s = 0;
  if (link_.connected()) s |= KILO_HOST_STATE_LINK_CONNECTED;
  if (b.alive(now, kBodyLostUs)) s |= KILO_HOST_STATE_BODY_ALIVE;
  if (b.has_hello) s |= KILO_HOST_STATE_HAS_HELLO;
  if (b.has_telemetry) s |= KILO_HOST_STATE_HAS_TELEMETRY;
  if (link_.contact()) s |= KILO_HOST_STATE_CONTACT;
  if (bridge_) s |= KILO_HOST_STATE_BRIDGE;
  if (flashing()) s |= KILO_HOST_STATE_FLASHING;
  if (controller_ >= 0) s |= KILO_HOST_STATE_CONTROLLED;
  return s;
}

uint16_t HostServer::telemetry_age_ms(uint64_t now) const {
  const BodyState& b = link_.state();
  if (!b.has_telemetry || now < b.telemetry_at_us) return 0xFFFFu;
  uint64_t ms = (now - b.telemetry_at_us) / 1000u;
  return ms >= 0xFFFFu ? (uint16_t)0xFFFFu : (uint16_t)ms;
}

void HostServer::fill_link_stats(kilo_host_link_stats_t& o) const {
  const LinkStats& s = link_.stats();
  o.frames_rx = s.frames_rx;
  o.frames_tx = s.frames_tx;
  o.bytes_rx = s.bytes_rx;
  o.bytes_tx = s.bytes_tx;
  o.decode_errors = s.decode_error_total();
  o.crc_errors = s.decode_errors[KILO_FRAME_BAD_CRC];
  o.heartbeats = s.heartbeats;
  o.goal_sends = s.goal_sends;
  o.commands = s.commands;
  o.retries = s.retries;
  o.timeouts = s.timeouts;
  o.nacks = s.nacks;
  o.dup_acks = s.dup_acks;
  o.tx_dropped = s.tx_dropped;
  o.tx_short = s.tx_short;
  o.reconnects = s.reconnects;
  o.disconnects = s.disconnects;
  o.goals_refused = s.goals_refused;
  o.goals_cleared = s.goals_cleared;
  o.hello_polls = s.hello_polls;
}

}  // namespace kilo
