// kilo-mind-host: the portable mind core (mind/mind.h) on Linux, for the
// virtual body (python -m kilo.vbody.core prints its pty) or a NyBoard on a
// USB adapter, or, with --lockstep, a virtual body that shares one simulated
// clock with it (body_port.h; the tests). It runs what the Circle kernel runs: the link (HELLO,
// HEARTBEAT, goals), the walker, the trick player and perception, and with
// --remote the IR remote (its A5 the behaviour runner); it logs
// link statistics once a second, with a STATS_REQ to the body each second
// to exercise the command path. With --listen it also serves the laptop
// channel (mind/net/host_server.h) on a TCP port, for
// `kilo --host 127.0.0.1:PORT`; it logs "listening on port N" (port 0
// picks a free one). The laptop channel includes flashing the body (
// mind/flash/flasher.h): the body's RESET line is the named pipe given by
// --reset-fifo (posix.h FifoResetGpio), which the fake optiboot body of
// kernel/host/tests/fake_optiboot.py reads. With --card DIR it also takes
// kernel updates (UPDATE_*, mind/update/updater.h): DIR stands for the SD
// card's FAT partition (kernel7.img, kernel7.new, kernel7.old there, posix.h
// DirStore); without --card UPDATE_BEGIN is refused UNSUPPORTED. With --card
// it also runs the boot-time flash check as the Pi does (mind/flash/
// cardflash.h): DIR/body.json and DIR/body.bin flashed once if the body
// runs another build, the outcome in DIR/body-result.txt; and --persist's
// body.bin and body.json go there (mind/flash/keeper.h). Without --card,
// FLASH_BEGIN with PERSIST is refused UNSUPPORTED.
//
// The laptop channel needs a key, as on the Pi: the clients' public keys come from
// --authorized-keys FILE (default: the checkout's kernel/keys/authorized_keys,
// which the Circle kernel builds in), so the tests use throwaway keys.
//
//   kilo-mind-host --port /dev/pts/N | --lockstep SOCKET [--listen [ADDR:]PORT] [--authorized-keys FILE] [--reset-fifo PATH]
//                  [--card DIR] [--duration S] [--verbose] [--remote] [--seed N] [--balance]
//                  [--camera] [--record-out FILE] [--set NUMBER=VALUE ...]
// --set: a number of the model other than the spec's ("loops.eyes.flashes=5"), for a study.
//
// --record-out: at the end, the flight recorder's blocks as they are in RAM, to FILE (the tests compare runs).
//
// --pictures: --camera, and sight's worker is told from the start that sight is in use (vision/worker.h use()), so the working
// picture and the whole frame are recorded as they are while a session or a mode has it in use.
// --camera: a camera that sends a generated test pattern (made_pictures.h); without it, no camera, as on a
// Pi with nothing in the connector.
//
// Exit status: 0 after --duration (or SIGINT/SIGTERM) with a HELLO seen;
// 1 no HELLO, or the port failed; 2 the body speaks another protocol
// (refusing to drive); 3 a laptop's controller sent REBOOT, or a kernel
// update was installed in --card DIR (the Circle kernel restarts the Pi
// there; this program stops); 64 bad usage.
#include <poll.h>
#include <memory>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "link/names.h"
#include "flash/cardflash.h"
#include "flash/flasher.h"
#include "flash/image.h"
#include "link/serial_link.h"
#include "net/host_server.h"
#include "net/noise.h"
#include "update/updater.h"

#include "body_port.h"
#include "core/numbers.h"
#include "mind.h"
#include "net_posix.h"
#include "made_pictures.h"
#include "posix.h"
#include "util/log.h"

#ifndef KILO_MIND_BUILD
#define KILO_MIND_BUILD 0
#endif
#ifndef KILO_AUTHORIZED_KEYS
#define KILO_AUTHORIZED_KEYS "kernel/keys/authorized_keys"
#endif

using namespace kilo;

namespace {

volatile sig_atomic_t g_stop = 0;

// The exit status after a laptop's REBOOT or an installed kernel update (the usage text lists it).
constexpr int kExitReboot = 3;

// The kernel updater's buffer: the largest image UPDATE_BEGIN may give, as on the Pi.
constexpr uint32_t kKernelImageMax = KILO_HOST_UPDATE_MAX_IMAGE;

// --authorized-keys: as many keys as a test or a household needs.
constexpr uint32_t kMaxKeys = 64;

void on_signal(int) { g_stop = 1; }

// Telemetry seen in the current one-second window.
struct Window : LinkListener {
  explicit Window(Clock& clock) : clock_(clock) {}

  void on_telemetry(const kilo_telemetry_t& t) override {
    uint64_t now = clock_.now_us();
    if (have_last) {
      uint64_t gap = now - last_us;
      if (gap > max_gap_us) max_gap_us = gap;
    }
    have_last = true;
    last_us = now;
    frames++;
    if (t.flags & KILO_TELEMETRY_FLAGS_OVERRUN) overruns++;
    if (t.tick_load > max_load) max_load = t.tick_load;
  }

  void reset() {
    frames = 0;
    overruns = 0;
    max_load = 0;
    max_gap_us = 0;
    polls = 0;
    poll_us = 0;
    poll_max_us = 0;
  }
  void add_poll(uint64_t us) {
    polls++;
    poll_us += us;
    if (us > poll_max_us) poll_max_us = us;
  }

  Clock& clock_;
  bool have_last = false;
  uint64_t last_us = 0;
  uint32_t frames = 0;
  uint32_t overruns = 0;  // TELEMETRY with the OVERRUN flag (a body tick overran)
  uint8_t max_load = 0;   // TELEMETRY.tick_load, 100 us units
  uint64_t max_gap_us = 0;
  uint32_t polls = 0;  // mind.poll() calls, their time and the longest (the kernel's "loop" line)
  uint64_t poll_us = 0;
  uint64_t poll_max_us = 0;
};

void log_stats(Log& log, const SerialLink& link, const Window& w) {
  const LinkStats& s = link.stats();
  const BodyState& b = link.state();
  logf(log, LogLevel::Info,
       "link: telemetry %u/s (max gap %u ms, total %u) rx %u frames, tx %u (%u heartbeats) "
       "decode errors %u (crc %u cobs %u len %u+%u type %u overflow %u)",
       w.frames, (unsigned)(w.max_gap_us / 1000u), b.telemetry_count, s.frames_rx, s.frames_tx, s.heartbeats,
       s.decode_error_total(), s.decode_errors[KILO_FRAME_BAD_CRC], s.decode_errors[KILO_FRAME_BAD_COBS],
       s.decode_errors[KILO_FRAME_BAD_LENGTH], s.decode_errors[KILO_FRAME_BAD_PAYLOAD_LEN],
       s.decode_errors[KILO_FRAME_UNKNOWN_TYPE], s.decode_errors[KILO_FRAME_OVERFLOW]);
  if (b.has_telemetry)
    logf(log, LogLevel::Info, "body: mode %s epoch %u tick %u rx_err %u tick_load max %u.%u ms overruns %u/%u",
         mode_name(b.telemetry.mode), b.telemetry.epoch, b.tick, b.telemetry.rx_err, w.max_load / 10u,
         w.max_load % 10u, w.overruns, w.frames);
  logf(log, LogLevel::Info, "commands %u retries %u timeouts %u nacks %u dup acks %u unmatched acks %u tx short %u",
       s.commands, s.retries, s.timeouts, s.nacks, s.dup_acks, s.unmatched_acks, s.tx_short);
  logf(log, LogLevel::Info, "loop: %u passes, mind.poll max %u mean %u us", w.polls, (unsigned)w.poll_max_us,
       (unsigned)(w.polls ? w.poll_us / w.polls : 0));
}

// The same second as data (LOOP), as the Circle kernel records it; this program has no UART of its own to report on.
void record_loop(Mind& mind, const Window& w) {
  kilo_rec_loop_t l = {};
  l.passes = (uint16_t)w.polls;
  l.clients = (uint8_t)mind.host().clients();
  l.poll_max = (uint32_t)w.poll_max_us;
  l.poll_mean = (uint32_t)(w.polls ? w.poll_us / w.polls : 0);
  l.telemetry = (uint16_t)w.frames;
  mind.link().stats().to_loop(&l);
  mind.recorder().loop(l);
}

int usage() {
  fprintf(stderr,
          "usage: kilo-mind-host --port PATH | --lockstep SOCKET [--listen [ADDR:]PORT] [--authorized-keys FILE] [--reset-fifo PATH]\n"
          "                      [--card DIR] [--duration SECONDS] [--verbose] [--remote] [--seed N]\n"
          "                      [--balance] [--record-mb N] [--light-sleep] [--camera] [--record-out FILE]\n"
          "  --lockstep SOCKET  a virtual body on one simulated clock with this program (kilo.vbody.core --lockstep)\n"
          "  --record-out FILE  the flight recorder's blocks at the end\n"
          "  --camera       a camera that sends a generated test pattern (else: no camera)\n"
          "  --pictures     --camera, with sight in use from the start: its pictures are recorded\n"
          "  --light-sleep  the remote's A7: LIMP once he lies still, the sleep 30 s of nothing later\n"
          "                 (mind/power/sleep.h; the loop\n"
          "                 itself does not slow down here; KILO_LIGHT_SLEEP on the Pi)\n"
          "  --record-mb N  the flight recorder's RAM, MB (default 16; the Pi has 256)\n"
          "  --authorized-keys FILE  the laptops' public keys --listen accepts (default %s)\n"
          "  --card DIR  take kernel updates (kilo update --host) into DIR as if it were the SD card, and\n"
          "              flash DIR/body.bin at start if the body runs another build (DIR/body-result.txt)\n"
          "exit status: 0 done (a HELLO seen), 1 no HELLO or the port failed, 2 the body speaks another\n"
          "             protocol, 3 REBOOT from a laptop client (kilo reboot --host) or a kernel\n"
          "             update installed in --card DIR (kilo update --host), 64 bad usage\n",
          KILO_AUTHORIZED_KEYS);
  return 64;
}

bool write_blocks(const char* path, const record::FlightStore& f) {
  FILE* out = fopen(path, "wb");
  if (out == nullptr) return false;
  bool ok = true;
  for (uint32_t s = f.first_seq(); !f.empty() && s <= f.last_seq(); s++)
    ok = fwrite(f.block(s), 1, f.used(s), out) == f.used(s) && ok;
  return fclose(out) == 0 && ok;
}

// The boot-time flash check's signals and the walk it stops (as the Circle kernel's CCardFlashHost).
class CardHost final : public CardFlashHost {
 public:
  explicit CardHost(Mind& mind) : mind_(mind) {}
  void card_signal(signals::Signal s, const char* why) override { mind_.signal(s, why); }
  void card_before_flash() override { mind_.requests().abort_walk(); }
  void card_flash_over(const kilo_rec_flash_t& f, const char* why) override {
    mind_.recorder().typed(KILO_WALK_RECORD_FLASH, &f, sizeof f, why);
  }
  void card_result_lost() override { mind_.recorder().result_lost(); }

 private:
  Mind& mind_;
};

}  // namespace

int main(int argc, char** argv) {
  const char* port = nullptr;
  bool lockstep = false;
  const char* record_out = nullptr;
  const char* listen = nullptr;
  const char* reset_fifo = nullptr;
  const char* card = nullptr;
  unsigned long record_mb = 16;  // the flight recorder's RAM here (the Pi's is record::kStoreBytes)
  const char* keys_path = KILO_AUTHORIZED_KEYS;
  double duration_s = -1;
  bool verbose = false;
  MindConfig cfg;
  static ModelNumbers numbers;  // --set
  cfg.mind_build = (uint32_t)KILO_MIND_BUILD;
  cfg.stats_period_ms = 1000;
  bool seeded = false;
  bool with_camera = false, pictures = false;
  for (int i = 1; i < argc; i++) {
    char* end;
    if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
      port = argv[++i];
    } else if (strcmp(argv[i], "--lockstep") == 0 && i + 1 < argc) {
      port = argv[++i];
      lockstep = true;
    } else if (strcmp(argv[i], "--record-out") == 0 && i + 1 < argc) {
      record_out = argv[++i];
    } else if (strcmp(argv[i], "--listen") == 0 && i + 1 < argc) {
      listen = argv[++i];
    } else if (strcmp(argv[i], "--reset-fifo") == 0 && i + 1 < argc) {
      reset_fifo = argv[++i];
    } else if (strcmp(argv[i], "--authorized-keys") == 0 && i + 1 < argc) {
      keys_path = argv[++i];
    } else if (strcmp(argv[i], "--card") == 0 && i + 1 < argc) {
      card = argv[++i];
    } else if (strcmp(argv[i], "--record-mb") == 0 && i + 1 < argc) {
      record_mb = strtoul(argv[++i], &end, 10);
      if (*end != '\0' || record_mb < 1 || record_mb > 256) return usage();
    } else if (strcmp(argv[i], "--light-sleep") == 0) {
      cfg.light_sleep = true;
    } else if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
      duration_s = strtod(argv[++i], &end);
      if (*end != '\0' || duration_s < 0) return usage();
    } else if (strcmp(argv[i], "--verbose") == 0) {
      verbose = true;
    } else if (strcmp(argv[i], "--camera") == 0) {
      with_camera = true;
    } else if (strcmp(argv[i], "--pictures") == 0) {
      with_camera = pictures = true;
    } else if (strcmp(argv[i], "--remote") == 0) {
      cfg.remote = true;
    } else if (strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
      cfg.seed = strtoull(argv[++i], &end, 10);
      if (*end != '\0') return usage();
      seeded = true;
    } else if (strcmp(argv[i], "--set") == 0 && i + 1 < argc) {
      char* to = strchr(argv[++i], '=');
      char why[160] = "--set NUMBER=VALUE";
      if (to != nullptr) *to = '\0';
      const double v = to != nullptr ? strtod(to + 1, &end) : 0;
      if (to == nullptr || end == to + 1 || *end != '\0' || !set_number(&numbers, argv[i], v, why)) {
        fprintf(stderr, "kilo-mind-host: %s\n", why);
        return 64;
      }
      cfg.numbers = &numbers;
    } else if (strcmp(argv[i], "--balance") == 0) {
      cfg.balance = true;
    } else {
      return usage();
    }
  }
  if (port == nullptr) return usage();

  struct sigaction sa;
  memset(&sa, 0, sizeof sa);
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  signal(SIGPIPE, SIG_IGN);  // a --reset-fifo reader that went away: write() fails with EPIPE instead

  std::unique_ptr<BodyPort> body;
  if (lockstep) body.reset(new LockstepPort);
  else body.reset(new RealPort);
  // Opened first: in lockstep the body gives the time everything below starts at.
  const bool opened = body->open(port);
  Serial& serial = body->serial();
  Clock& clock = body->clock();
  StderrLog stderr_log(clock, verbose ? LogLevel::Debug : LogLevel::Info);
  if (!seeded) cfg.seed = clock.now_us() ^ ((uint64_t)getpid() << 20);  // (logged)
  PosixListener listener;
  static PosixRandom random;
  static AuthorizedKey keys[kMaxKeys];
  uint32_t n_keys = 0;
  if (listen != nullptr) {
    char err[256];
    if (!load_authorized_keys(keys_path, keys, kMaxKeys, &n_keys, err, sizeof err)) {
      fprintf(stderr, "kilo-mind-host: --authorized-keys: %s\n", err);
      return 1;
    }
    cfg.authorized_keys = keys;
    cfg.authorized_key_count = n_keys;
    cfg.random = &random;
  }
  // Kilo's sounds: the build packed kernel/sounds/*.wav (tools/pack_sounds.py) as for the
  // kernel; they "play" into a buffer for as long as they would on the Pi (no audio here).
  static sound::TimedOutput sound_out(clock);
  cfg.sounds = sound::kSounds;
  cfg.sound_count = sound::kSoundCount;
  cfg.sound_output = &sound_out;
  // static: the Mind holds ~60 KB of buffers (the laptop channel's, perception's windows)
  static Mind mind(serial, clock, stderr_log, listen != nullptr ? &listener : nullptr, cfg);
  Log& log = mind.log();  // every line: the RAM ring (`kilo log --host`), then stderr
  mind.attach_log(new LogEntry[LogRing::kLines], LogRing::kLines);
  if (!opened) {
    logf(log, LogLevel::Error, "%s", body->error());
    return 1;
  }
  if (!serial.set_baud(KILO_BAUD)) logf(log, LogLevel::Warn, "cannot set %u baud on %s", (unsigned)KILO_BAUD, port);
  logf(log, LogLevel::Info, "port %s at %u baud", port, (unsigned)KILO_BAUD);

  Window window(clock);
  FifoResetGpio gpio(reset_fifo, log);
  static FlashImage image;  // 32 KB
  static Flasher flasher(serial, clock, gpio, mind.link(), log);
  mind.host().attach_flasher(flasher, image);  // the Mind's poll() serves and polls it
  // --card: the kernel updater on a directory, its 4 MB buffer on the heap
  // (as on the Pi); they live until the program ends.
  KernelUpdater* updater = nullptr;
  CardFlash* card_flash = nullptr;
  BodyKeeper* keeper = nullptr;
  if (card != nullptr) {
    DirStore* store = new DirStore(card, log);
    updater = new KernelUpdater(new uint8_t[kKernelImageMax], kKernelImageMax, *store, clock, log);
    mind.host().attach_updater(*updater);  // polled by the Mind's poll() too
    logf(log, LogLevel::Info, "kernel updates go to %s (--card)", card);
    // The boot-time flash check on the same store, with a 32 KB image of its own (as on the Pi).
    static FlashImage card_image;
    static CardHost card_host(mind);
    card_flash = new CardFlash(*store, card_image, flasher, mind.link(), mind.kilo().now.battery, clock, log);
    card_flash->set_ring(&mind.log());
    card_flash->set_host(&card_host);
    card_flash->set_mind_build((uint32_t)KILO_MIND_BUILD);
    // --persist's body.bin and body.json, on the same store (as on the Pi).
    keeper = new BodyKeeper(*store, flasher, log);
    mind.host().attach_keeper(*keeper);
  }
  mind.set_tap(&window);
  // The flight recorder's store, on the heap, once (as on the Pi; --record-mb
  // MB here): every frame, log line, walk and trick, for `kilo runs --host`
  // and `kilo record fetch --host`. With --card DIR its saver writes
  // DIR/kilorec once a second, as on the Pi. A save's calls go
  // through the hand-over (record/card_hand.h) as on the Pi; here the loop
  // runs them itself, right after each pass, where the Pi's core 1 would.
  uint32_t record_bytes = (uint32_t)(record_mb << 20);
  mind.attach_recorder(new uint8_t[record_bytes], record_bytes);
  DirRecordCard* record_card = nullptr;
  record::CardHand* card_hand = nullptr;
  if (card != nullptr) {
    record_card = new DirRecordCard(card, log);
    card_hand = new record::CardHand;
    mind.attach_saver(*new record::Saver(clock, log, mind.recorder(), mind.log(), *record_card, *card_hand));
  }
  if (listen != nullptr) {
    if (!listener.open(listen)) {
      logf(log, LogLevel::Error, "%s", listener.error());
      return 1;
    }
    logf(log, LogLevel::Info, "listening on port %u (--listen %s; mind build %08x)", (unsigned)listener.port(),
         listen, (unsigned)KILO_MIND_BUILD);
    logf(log, n_keys > 0 ? LogLevel::Info : LogLevel::Warn, "%u authorized keys from %s%s", (unsigned)n_keys,
         keys_path, n_keys > 0 ? "" : ": every laptop will be refused");
    for (uint32_t k = 0; k < n_keys; k++) {
      char fp[17];
      noise::fingerprint(keys[k].key, fp);
      logf(log, LogLevel::Info, "  key %s %s", fp, keys[k].name);
    }
  }
  static made::MadeCamera pattern(clock, with_camera);
  mind.attach_camera(pattern);
  static vision::Worker vision(clock, pattern, mind.kilo().body);  // the loop runs it here (vision/worker.h)
  if (with_camera) mind.attach_vision(vision, false);
  if (pictures) vision.use(true);
  static map::Worker around(clock, mind.kilo().body);
  if (with_camera) mind.attach_map(around, false);
  mind.start();
  if (card_flash != nullptr) {
    mind.hold_ready(true);  // not ready until the check is over (as on the Pi)
    card_flash->begin();
  }

  const uint64_t start = clock.now_us();
  const uint64_t end = duration_s >= 0 ? start + (uint64_t)(duration_s * 1e6) : UINT64_MAX;
  uint64_t next_report = start + 1000000u;
  int status = 0;
  SerialLink& link = mind.link();
  while (!g_stop && clock.now_us() < end) {
    uint64_t t_poll = clock.now_us();
    mind.poll();
    window.add_poll(clock.now_us() - t_poll);
    if (card_hand != nullptr) card_hand->serve(*record_card, clock);  // the card's core's turn
    if (keeper != nullptr) keeper->poll(!mind.host().link_paused() && !updater->busy());
    if (card_flash != nullptr && !card_flash->done()) {
      card_flash->poll(!mind.host().link_paused() && !updater->busy());
      if (card_flash->done()) mind.hold_ready(false);
    }
    if (!link.connected()) {
      logf(log, LogLevel::Error, "port %s failed", port);
      status = 1;
      break;
    }
    if (link.state().proto_ok == 0) {
      status = 2;
      break;
    }
    if (mind.reboot_requested()) {  // its OK is sent (HostServer flushed it); closing tells the client the rest
      bool updated = updater != nullptr && updater->status().phase == KILO_UPDATE_PHASE_DONE;
      logf(log, LogLevel::Warn, "%s: exiting with status %d",
           updated ? "kernel update installed in --card" : "REBOOT from the laptop", kExitReboot);
      status = kExitReboot;
      break;
    }
    uint64_t now = clock.now_us();
    if (now >= next_report) {
      next_report += 1000000u;
      log_stats(log, link, window);
      record_loop(mind, window);
      window.reset();
    }
    struct pollfd p[1 + PosixListener::kSlots];
    uint32_t np = 0;
    if (listen != nullptr) {
      p[np++] = {listener.fd(), POLLIN, 0};
      for (uint32_t s = 0; s < PosixListener::kSlots; s++) {
        PosixConn* c = static_cast<PosixConn*>(listener.conn(s));
        if (c->is_open()) p[np++] = {c->fd(), POLLIN, 0};
      }
    }
    body->wait(p, np);  // wake on input, else every 2 ms for the timers
  }
  if (status == 0 && !link.state().has_hello) {
    logf(log, LogLevel::Error, "no HELLO from the body");
    status = 1;
  }
  log_stats(log, link, window);
  record_loop(mind, window);
  if (mind.runner().ticks() > 0)
    logf(log, LogLevel::Info, "behaviour: %u ticks, %u overruns%s", (unsigned)mind.runner().ticks(),
         (unsigned)mind.runner().overruns(), mind.poweroff_requested() ? ", poweroff requested" : "");
  if (record_out != nullptr && !write_blocks(record_out, mind.recorder().flight())) {
    logf(log, LogLevel::Error, "cannot write %s", record_out);
    status = 1;
  }
  listener.close();
  body->close();
  return status;
}
