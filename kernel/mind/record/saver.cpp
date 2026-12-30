#include "record/saver.h"
#include "proto/kilo_names.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {
namespace record {

namespace {

constexpr char kDir[] = "kilorec";
constexpr char kMapDir[] = "kilomap", kMapNew[] = "kilomap/map.new", kMapAside[] = "kilomap/map.aside";
constexpr const char* kMap = kMapFile;
constexpr char kBench[] = "kilorec/bench.tmp";
constexpr uint32_t kRunsMagic = 0x4E55524Bu;  // "KRUN"
constexpr uint32_t kRunsVersion = 1;
constexpr uint32_t kBenchSize[Saver::kBenchSizes] = {512, 4096, 16384};

struct RunsHeader {
  uint32_t magic, version, boot, count;
};

// "123" at s: the number and where it ended; false (end untouched) if no digit or over 32 bits.
bool number(const char* s, uint32_t* v, const char** end) {
  const char* p = parse_dec_u32(s, s + str_len(s), v);
  if (p == nullptr) return false;
  *end = p;
  return true;
}

}  // namespace

Saver::Saver(Clock& clock, Log& log, Recorder& recorder, LogRing& ring, RecordCard& card, CardHand& hand)
    : clock_(clock), log_(log), rec_(recorder), ring_(ring), card_(card), hand_(hand) {}

void Saver::file_name(char* out, uint32_t n, uint32_t boot, uint32_t seq, const char* ext) const {
  format(out, n, "%s/b%05u-s%07u.%s", kDir, (unsigned)boot, (unsigned)seq, ext);
}

void Saver::boot_name(char* out, uint32_t n, uint32_t boot, const char* ext) const {
  format(out, n, "%s/b%05u.%s", kDir, (unsigned)boot, ext);
}

uint8_t Saver::state() const {
  if (phase_ == Phase::NoCard || phase_ == Phase::Scan) return KILO_RECORD_CARD_STATE_NONE;
  if (behind_) return KILO_RECORD_CARD_STATE_BEHIND;
  if (clock_.now_us() < backoff_until_) return KILO_RECORD_CARD_STATE_BACKOFF;
  return job_ != Job::None ? KILO_RECORD_CARD_STATE_SAVING : KILO_RECORD_CARD_STATE_IDLE;
}

uint32_t Saver::unsaved_bytes() const {
  const FlightStore& f = rec_.flight();
  uint32_t unsaved = 0;
  for (uint32_t q = saved_seq_ > f.first_seq() ? saved_seq_ : f.first_seq(); !f.empty() && q < f.next_seq(); q++)
    unsaved += f.used(q);
  return unsaved;
}

void Saver::fill_status(kilo_host_rec_status_t& s) const {
  s.card_state = state();
  s.save_on = 1;
  s.saved_seq = saved_seq_;
  s.unsaved_bytes = unsaved_bytes();
  s.card_bytes = card_bytes_ > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)card_bytes_;
  s.card_files = (uint16_t)n_files_;
  uint32_t boots = 0, last = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < n_files_; i++)
    if (files_[i].boot != boot_ && files_[i].boot != last) {
      boots++;
      last = files_[i].boot;
    }
  s.card_boots = (uint16_t)boots;
  s.writes = writes_;
  s.write_max_us = write_max_us_;
  s.slow_writes = slow_;
  s.card_errors = errors_;
}

bool Saver::has_card_blocks(uint32_t boot) const {
  for (uint32_t i = 0; i < n_files_; i++)
    if (files_[i].boot == boot) return true;
  return false;
}

// ---- files ------------------------------------------------------------------------------

void Saver::add_file(uint32_t boot, uint32_t seq, uint32_t size) {
  if (n_files_ == kMaxFiles) return;  // the cap removes the oldest first (Cap)
  uint32_t i = n_files_;
  while (i > 0 && (files_[i - 1].boot > boot || (files_[i - 1].boot == boot && files_[i - 1].seq > seq))) {
    files_[i] = files_[i - 1];
    i--;
  }
  files_[i] = {boot, seq, size};
  n_files_++;
  card_bytes_ += size;
}

void Saver::drop_file(uint32_t i) {
  card_bytes_ -= files_[i].size;
  for (uint32_t k = i; k + 1 < n_files_; k++) files_[k] = files_[k + 1];
  n_files_--;
  // the reader's place in the table: the same file, or (it was the one removed) a file that is not there: it fails
  if (rd_.on && !rd_.log && i < rd_.file) rd_.file--;
  else if (rd_.on && !rd_.log && i == rd_.file && !rd_.done_files) rd_.lost = true;
  count_unfetched();
}

void Saver::count_unfetched() {
  uint64_t n = 0;
  for (uint32_t i = 0; i < n_files_; i++)
    if (files_[i].boot > known_boot_) n += files_[i].size;
  unfetched_pct_ = cap_bytes_ != 0 ? (uint32_t)(n * 100u / cap_bytes_) : 100;
}

int32_t Saver::oldest_file() const { return n_files_ > 0 ? 0 : -1; }

// ---- timing -----------------------------------------------------------------------------

// A call the loop made itself (it waited for it).
void Saver::timed(uint64_t t0, const char* what) {
  uint64_t dt = clock_.now_us() - t0;
  uint32_t us = dt > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)dt;
  loop_calls_++;
  if (us > loop_max_us_) loop_max_us_ = us;
  took(us, what);
}

// Any call's own time: the loop's (timed) or the card core's (its result's took_us).
void Saver::took(uint32_t dt, const char* what) {
  uint64_t now = clock_.now_us();
  if (dt > write_max_us_) {
    write_max_us_ = dt;
    write_max_what_ = what;
  }
  if (dt > kSlowUs) {
    // A save's calls are the card core's; the loop's own only in quiet passes (the board holds its pose, its
    // watchdog is 500 ms): a slow one is reported, at most one line every kSlowSayUs, and the saving goes on.
    slow_++;
    if (!slow_said_ || now - slow_said_us_ >= kSlowSayUs) {
      slow_said_ = true;
      slow_said_us_ = now;
      kilo_rec_card_t c = {};
      c.event = KILO_CARD_EVENT_CALL_SLOW;
      c.took = dt / 1000u;
      c.count = slow_;
      say(c, what);
    }
  }
}

// A card call failed: the save over, the file it had open closed (Abort: the card core's next call), tried
// again after the back-off (kRetryUs, doubling to kRetryMaxUs), for as long as it takes. Each failure a
// record and a trouble.
void Saver::failure(const char* what) {
  errors_++;
  failures_++;
  troubles_++;
  // a block file cut short in the middle of a block: the next blocks go into a new file (the torn block is the
  // old one's last; its CRC tells the laptop)
  if (job_ == Job::BlocksWrite || job_ == Job::BlocksClose) file_seq_ = kNoFile;
  job_ = file_open_ ? Job::Abort : Job::None;
  file_open_ = false;
  bench_.on = false;
  backoff_us_ = backoff_us_ == 0 ? kRetryUs : (backoff_us_ * 2 > kRetryMaxUs ? kRetryMaxUs : backoff_us_ * 2);
  backoff_until_ = clock_.now_us() + backoff_us_;
  kilo_rec_card_t c = {};
  c.event = KILO_CARD_EVENT_CALL_FAILED;
  c.count = failures_;
  say(c, what);
}

bool Saver::timed_ok(RecordCard::Result r, uint64_t t0, const char* what) {
  timed(t0, what);
  if (r == RecordCard::Result::Failed) {
    failure(what);
    return false;
  }
  return true;  // failures_ counts on until a whole save is done
}

// ---- the pass ---------------------------------------------------------------------------

void Saver::poll(const Moment& m) {
  uint64_t now = clock_.now_us();
  safe_ = m.safe;
  // The card core's call: nothing more until it is done; its result first.
  if (handed_) {
    if (!hand_.done()) {
      watch_behind(m, now);
      return;
    }
    complete_save();
  }
  watch_behind(m, now);
  if (job_ == Job::Abort) {  // a failed call's open file closed first, the back-off or not
    if (m.card_free) issue_save();
    return;
  }
  if (!m.safe && bench_.on) return step_bench(false);  // the body moved: the bench stops
  if (now < backoff_until_) return;
  // The loop's own calls: only in a quiet pass.
  if (phase_ == Phase::NoCard) {
    if (!m.safe) return;
    if (!card_.ready()) {  // the first ready() mounts the card
      if (no_card_us_ == 0) no_card_us_ = now;
      return;
    }
    phase_ = Phase::Scan;
    job_ = Job::ScanDir;
  }
  if (phase_ == Phase::Scan) {
    if (m.safe) step_scan();
    return;
  }
  if (bench_.on) return step_bench(m.limp);
  // A reader takes the card's time between saves (read() makes no card call while a job runs): a save that is
  // due closes its file first (Job::ReaderClose), and the reader opens it again where it was.
  // A save's calls: to the card's core, moving or not, while no one else has the card.
  if (!m.card_free) return;
  if (job_ != Job::None) return issue_save();
  // The map's file, once: after the first save, so that what the card has of this boot says it was next.
  if (map_due_ && saves_ != 0 && !rd_.on) {
    job_ = Job::MapOpen;
    map_off_ = 0;
    return issue_save();
  }
  // A delete: the loop's, a file a quiet pass between saves.
  if (delete_on_ && m.safe && !rd_.on) return step_delete();
  if (want_save(now)) {
    begin_save();
    if (job_ != Job::None) issue_save();
  }
}

bool Saver::request_delete(uint32_t boot, uint32_t* files) {
  uint32_t n = 0;
  for (uint32_t i = 0; i < n_files_; i++)
    if (files_[i].boot != boot_ && (boot == 0xFFFFFFFFu || files_[i].boot == boot)) n++;
  *files = n;  // the boots' .run and .log go with them
  if (boot == boot_ || !scanned()) return false;
  delete_boot_ = boot;
  delete_on_ = true;
  return true;
}

// ---- the scan ---------------------------------------------------------------------------

void Saver::step_scan() {
  uint64_t t0 = clock_.now_us();
  switch (job_) {
    case Job::ScanDir: {
      RecordCard::Result r = card_.make_dir(kDir);
      if (!timed_ok(r, t0, "making kilorec/")) {
        phase_ = Phase::NoCard;  // the scan again after the back-off
        if (no_card_us_ == 0) no_card_us_ = t0;
        return;
      }
      r = card_.list_begin(kDir);
      if (r != RecordCard::Result::Ok) {
        failure("listing kilorec/");
        phase_ = Phase::NoCard;
        if (no_card_us_ == 0) no_card_us_ = t0;
        return;
      }
      job_ = Job::ScanList;
      return;
    }
    case Job::ScanList: {
      char name[48];
      uint32_t size = 0;
      RecordCard::Result r = card_.list_next(name, sizeof name, &size);
      timed(t0, "listing kilorec/");
      if (r == RecordCard::Result::Ok) {
        uint32_t boot = 0, seq = 0;
        const char* p;
        if (ends_with(name, ".tmp") || ends_with(name, ".rtm")) {
          if (n_clean_ < 16) format(clean_[n_clean_++], sizeof clean_[0], "%s/%s", kDir, name);
          if (ends_with(name, ".rtm") && name[0] == 'b' && number(name + 1, &boot, &p) && boot >= boot_) boot_ = boot;
        } else if (name[0] == 'b' && number(name + 1, &boot, &p)) {
          if (boot > boot_) boot_ = boot;  // boot_ holds the highest so far
          if (p[0] == '-' && p[1] == 's' && number(p + 2, &seq, &p) && str_eq(p, ".krc")) add_file(boot, seq, size);
          else if (str_eq(p, ".run") && n_run_boots_ < 64) run_boots_[n_run_boots_++] = boot;
          else if (str_eq(p, ".log") && n_log_boots_ < 64) log_boots_[n_log_boots_++] = boot;
          else if (str_eq(p, ".known") && boot > known_boot_) known_boot_ = boot;
        }
        return;
      }
      // the end of the listing: this boot's number
      boot_ = boot_ + 1;
      rec_.flight().set_boot(boot_);
      logf(log_, LogLevel::Info, "card: kilorec/ has %u files (%u KB) of earlier boots; this is boot %u",
           (unsigned)n_files_, (unsigned)(card_bytes_ >> 10), (unsigned)boot_);
      if (!cap_set_) {
        uint64_t size = card_.capacity(), reserve = (uint64_t)KILO_HOST_RECORD_CARD_RESERVE_MB << 20;
        if (size > reserve + kCapBytes) cap_bytes_ = size - reserve;
        uint64_t most = (uint64_t)KILO_HOST_RECORD_CARD_MAX_MB << 20;  // what the table of files can hold
        if (cap_bytes_ > most) cap_bytes_ = most;
      }
      count_unfetched();
      logf(log_, LogLevel::Info, "card: room for %u MB of recordings; %u%% of it is boots nobody has fetched (after "
           "boot %u)", (unsigned)(cap_bytes_ >> 20), (unsigned)unfetched_pct_, (unsigned)known_boot_);
      job_ = Job::ScanClean;
      return;
    }
    case Job::ScanClean: {
      if (n_clean_ == 0) {
        job_ = Job::ScanRuns;
        run_boot_i_ = 0;
        // newest boots first: they fill the card run table
        for (uint32_t i = 1; i < n_run_boots_; i++)
          for (uint32_t k = i; k > 0 && run_boots_[k - 1] < run_boots_[k]; k--) {
            uint32_t t = run_boots_[k];
            run_boots_[k] = run_boots_[k - 1];
            run_boots_[k - 1] = t;
          }
        return;
      }
      RecordCard::Result r = card_.remove(clean_[--n_clean_]);  // a power cut's half file
      timed(t0, "removing a half-written file");
      if (r == RecordCard::Result::Ok) logf(log_, LogLevel::Info, "card: removed %s (a save cut short)", clean_[n_clean_]);
      return;
    }
    case Job::ScanRuns: {
      if (run_boot_i_ >= n_run_boots_ || n_card_runs_ >= kMaxCardRuns) {
        if (file_open_) {
          card_.close();
          file_open_ = false;
        }
        if (n_card_runs_ > 0)
          logf(log_, LogLevel::Info, "card: %u runs of earlier boots listed (kilo runs --host)", (unsigned)n_card_runs_);
        // The recordings are listed: saving begins. The map's file is read after the first save (poll()), which
        // puts this on the card: a recording that ends with MAP_NEXT is of a start that got no further than the map.
        card_.make_dir(kMapDir);
        timed(t0, "making kilomap/");
        phase_ = Phase::Idle;
        job_ = Job::None;
        map_due_ = true, map_due_us_ = clock_.now_us();
        kilo_rec_card_t c = {};
        c.event = KILO_CARD_EVENT_MAP_NEXT;
        say(c, kMap);
        return;
      }
      uint32_t boot = run_boots_[run_boot_i_];
      if (!file_open_) {
        char name[40];
        boot_name(name, sizeof name, boot, "run");
        RecordCard::Result r = card_.open(name);
        timed(t0, "opening a run index");
        if (r != RecordCard::Result::Ok) {
          run_boot_i_++;
          return;
        }
        file_open_ = true;
        scan_off_ = 0;
        RunsHeader h;
        if (card_.read((uint8_t*)&h, sizeof h) != (int32_t)sizeof h || h.magic != kRunsMagic ||
            h.version != kRunsVersion || h.boot != boot) {
          card_.close();
          file_open_ = false;
          run_boot_i_++;
        }
        return;
      }
      Run r;
      int32_t n = card_.read((uint8_t*)&r, sizeof r);
      timed(t0, "reading a run index");
      if (n != (int32_t)sizeof r) {
        card_.close();
        file_open_ = false;
        run_boot_i_++;
        return;
      }
      if (n_card_runs_ < kMaxCardRuns && r.end_us != 0) {
        CardRun& c = card_runs_[n_card_runs_++];
        c.boot = boot;
        c.run = r;
        c.run.flags = (uint8_t)((r.flags & ~KILO_WALK_FLAGS_RECORDING) | KILO_WALK_FLAGS_SAVED | KILO_WALK_FLAGS_EARLIER_BOOT);
      }
      return;
    }
    default:
      job_ = Job::ScanDir;
      return;
  }
}

// His map's file is read, or there is none to read: n bytes of it to whoever keeps it (0: he begins with none).
// unread: there is one, and the card did not open it or read it whole.
void Saver::map_done(uint32_t n, bool unread) {
  map_due_ = false;
  job_ = Job::None;
  if (map_ != nullptr) map_->map_read(n, unread);
}

// A call of the map's reading came back. No file: he begins with none. One that the card does not open or read whole:
// he begins with none, and the keeper is told that it is there unread (one too long to be his is cut short at the room
// there is, and set aside when the keeper says so).
void Saver::map_read_done(const CardCall& c, RecordCard::Result r) {
  uint32_t most = 0;
  uint8_t* room = map_ != nullptr ? map_->map_room(&most) : nullptr;
  switch (job_) {
    case Job::MapOpen:
      if (r == RecordCard::Result::Missing && map_new_ == New::NotAsked) {
        // (the power may have gone after the old one was removed and before the new one had its name: it is given it now)
        map_new_ = New::ToName;
        job_ = Job::MapName;
        return;
      }
      if (r != RecordCard::Result::Ok) return map_done(0, r != RecordCard::Result::Missing);
      file_open_ = true;
      map_unread_ = false;
      job_ = Job::MapRead;
      return;
    case Job::MapName:
      if (r != RecordCard::Result::Ok) return map_done(0);
      map_new_ = New::Named;
      job_ = Job::MapOpen;
      return;
    case Job::MapRead:
      if (r != RecordCard::Result::Ok || room == nullptr) map_off_ = 0, map_unread_ = r != RecordCard::Result::Ok;  // (not read whole, or its keeper waits no longer)
      else if (c.len != 0 && map_off_ < most) {
        const uint32_t n = c.len < most - map_off_ ? c.len : most - map_off_;
        mem_copy(room + map_off_, c.data, n);
        map_off_ += n;
        return;
      }
      job_ = Job::MapReadClose;
      return;
    default:  // MapReadClose
      file_open_ = false;
      return map_done(map_off_, map_unread_);
  }
}

// The map's keeper has something for the card: a map to save, or its file to set aside or remove.
bool Saver::map_part() const {
  uint32_t n = 0;
  return map_ != nullptr && (map_->map_to_save(&n) != nullptr || map_->map_file() != MapStore::File::Keep);
}

// ---- saving -----------------------------------------------------------------------------

// Anything recorded that is not on the card: sealed blocks, the open block's records, log lines, the run index.
bool Saver::data_waiting() const {
  const FlightStore& f = rec_.flight();
  uint32_t sealed_end = f.empty() ? 0 : (f.open() ? f.last_seq() : f.next_seq());
  uint32_t from = saved_seq_ > f.first_seq() ? saved_seq_ : f.first_seq();
  bool open_data = f.open() && f.used(f.last_seq()) > kBlockHeader;
  return sealed_end > from || open_data || ring_.next_seq() != log_seq_ ||
         (rec_.runs_changed() != runs_saved_ && rec_.runs_kept() > 0) || map_part();
}

// Once a second while anything new waits; at once after a run's end and at REC_SAVE.
bool Saver::want_save(uint64_t now) const {
  if (!data_waiting()) return false;
  bool run_new = rec_.last_run_end_us() > last_run_saved_us_;
  return save_now_ || run_new || now - last_save_us_ >= kSaveEveryUs;
}

void Saver::begin_save() {
  FlightStore& f = rec_.flight();
  uint64_t now = clock_.now_us();
  if (f.open() && f.used(f.last_seq()) > kBlockHeader) f.seal();  // what is recorded so far goes with this save
  bool run_new = rec_.last_run_end_us() > last_run_saved_us_;
  metrics_due_ = metrics_due_ || save_now_ || run_new || last_metrics_us_ == 0 || now - last_metrics_us_ >= kMetricsEveryUs;
  cap_done_ = false;
  if (rd_.opened) job_ = Job::ReaderClose;
  else next_save_part();
}

// The blocks into the block file, the run index, the log, the cap, done.
void Saver::next_save_part() {
  const FlightStore& f = rec_.flight();
  if (!f.empty() && saved_seq_ < f.first_seq()) {
    kilo_rec_card_t c = {};
    c.event = KILO_CARD_EVENT_BLOCKS_LOST;
    c.first = saved_seq_;
    c.count = f.first_seq() - saved_seq_;
    say(c, "");
    saved_seq_ = f.first_seq();
    file_seq_ = kNoFile;  // a gap: the next blocks start a file of their own
  }
  uint32_t sealed_end = f.empty() ? 0 : (f.open() ? f.last_seq() : f.next_seq());
  if (!f.empty() && saved_seq_ < sealed_end) {
    save_end_ = sealed_end;
    save_seq_ = saved_seq_;
    save_off_ = 0;
    save_size_ = 0;
    job_ = Job::BlocksOpen;
    return;
  }
  if (rec_.runs_changed() != runs_saved_ && rec_.runs_kept() > 0) {
    job_ = Job::RunsCreate;
    return;
  }
  if (ring_.next_seq() != log_seq_ || metrics_due_) {
    job_ = Job::LogOpen;
    return;
  }
  if (map_part()) {
    uint32_t n = 0;
    const MapStore::File file = map_->map_file();
    job_ = file == MapStore::File::Aside ? Job::MapAsideRemove : file == MapStore::File::Remove ? Job::MapDropNew : Job::MapCreate;
    if (job_ == Job::MapCreate) map_->map_to_save(&n), map_n_ = n, map_off_ = 0;
    return;
  }
  if (!cap_done_ && (card_bytes_ > cap_bytes_ || n_files_ >= kMaxFiles)) {
    job_ = Job::Cap;
    return;
  }
  job_ = Job::None;
  saves_++;
  uint64_t now = clock_.now_us();
  last_save_us_ = now;
  if (rec_.last_run_end_us() > last_run_saved_us_) run_saves_++;  // a run's end is on the card now
  last_run_saved_us_ = rec_.last_run_end_us();
  save_now_ = false;
  failures_ = 0;
  backoff_us_ = 0;
  saved_ok(now);
}

// A save ended: what was waiting is on the card. The stretch it waited, and BEHIND's end.
void Saver::saved_ok(uint64_t now) {
  uint64_t waited = now > ok_us_ ? now - ok_us_ : 0;
  if (waited > behind_max_us_) behind_max_us_ = waited;
  if (behind_) {
    kilo_rec_card_t c = {};
    c.event = KILO_CARD_EVENT_SAVING_AGAIN;
    c.waited = (uint32_t)(waited / 1000000u);
    say(c, "");
  }
  behind_ = false;
  ok_us_ = now;
}

// BEHIND: nothing saved for kBehindUs with data waiting. Each pass.
void Saver::watch_behind(const Moment& m, uint64_t now) {
  if (ok_us_ == 0) ok_us_ = now;  // the first pass
  if (job_ == Job::None && !data_waiting()) {  // nothing to save (a save ended, or nothing new)
    if (behind_) saved_ok(now);
    ok_us_ = now;
    return;
  }
  // (a save that ended later in this same pass stamped ok_us_ after this pass's now: nothing has waited)
  uint64_t waited = now > ok_us_ ? now - ok_us_ : 0;
  if (behind_ ? now - behind_said_us_ < kBehindRepeatUs : waited < kBehindUs) return;
  kilo_rec_card_t c = {};
  c.event = KILO_CARD_EVENT_BEHIND;
  c.waited = (uint32_t)(waited / 1000000u);
  const char* what = "";
  if (phase_ == Phase::NoCard && !m.safe) c.why = KILO_CARD_WHY_NO_MOMENT, what = m.busy;
  else if (phase_ == Phase::NoCard) c.why = card_.ready() ? KILO_CARD_WHY_READING : KILO_CARD_WHY_NO_CARD;
  else if (phase_ == Phase::Scan) c.why = KILO_CARD_WHY_READING;
  else if (now < backoff_until_ || failures_ > 0) c.why = KILO_CARD_WHY_CALLS_FAIL;
  else if (hand_.closed()) c.why = KILO_CARD_WHY_CORE_CLOSED;
  else if (handed_) c.why = KILO_CARD_WHY_CALL_HANGS, what = pend_what_;
  else if (!m.card_free) c.why = KILO_CARD_WHY_TAKEN, what = m.taken;
  else if (bench_.on) c.why = KILO_CARD_WHY_BENCH;
  else c.why = KILO_CARD_WHY_SAVE_HANGS;
  behind_ = true;
  behind_said_us_ = now;
  troubles_++;
  say(c, what);
}

// A CARD record, and the log's line of it: a laptop that listens now sees it before the card has it.
void Saver::say(kilo_rec_card_t c, const char* what) {
  c.waiting = unsaved_bytes() >> 10;
  rec_.typed(KILO_WALK_RECORD_CARD, &c, sizeof c, what != nullptr ? what : "");
  logf(log_, c.event == KILO_CARD_EVENT_SAVING_AGAIN || c.event == KILO_CARD_EVENT_MAP_NEXT ? LogLevel::Info : LogLevel::Warn,
       "card: %s why=%s what=\"%s\" waited=%us waiting=%uKB took=%ums first=%u count=%u", kilo_card_event_name(c.event),
       kilo_card_why_name(c.why), what != nullptr ? what : "", (unsigned)c.waited, (unsigned)c.waiting, (unsigned)c.took,
       (unsigned)c.first, (unsigned)c.count);
}

uint32_t Saver::fill_log(uint8_t* buf, uint32_t n) {
  uint32_t len = 0;
  if (log_seq_ < ring_.first_seq()) {
    int k = format((char*)buf, n, "0 W (%u lines of the log were overwritten before this save)\n",
                   (unsigned)(ring_.first_seq() - log_seq_));
    len += (uint32_t)k;
    log_seq_ = ring_.first_seq();
  }
  static const char kTag[] = "DIWE";
  while (log_seq_ < ring_.next_seq()) {
    const LogEntry* e = ring_.get(log_seq_);
    if (e == nullptr) break;
    if (len + e->len + 16 > n) return len;
    len += (uint32_t)format((char*)buf + len, n - len, "%u %c %s\n", (unsigned)e->t_ms,
                            kTag[(unsigned)e->level & 3u], e->text);
    log_seq_++;
  }
  if (metrics_due_ && metrics_ != nullptr) {
    uint32_t lines = metrics_->metric_lines();
    uint32_t t_ms = (uint32_t)(clock_.now_us() / 1000u);
    if (len + lines * 210u > n) return len;  // next write
    for (uint32_t i = 0; i < lines; i++) {
      char line[204];
      metrics_->metric_line(i, line, sizeof line);
      len += (uint32_t)format((char*)buf + len, n - len, "%u M %s\n", (unsigned)t_ms, line);
    }
    last_metrics_us_ = clock_.now_us();
  }
  metrics_due_ = false;
  return len;
}

// One call to the card's core: the slot filled (a write's bytes already in it), handed over. The job it is for
// and its name stay for the result.
bool Saver::hand_over(CardCall::Op op, const char* path, const char* path2, uint32_t len, const char* what) {
  CardCall& c = hand_.call();
  c.op = op;
  format(c.path, sizeof c.path, "%s", path != nullptr ? path : "");
  format(c.path2, sizeof c.path2, "%s", path2 != nullptr ? path2 : "");
  c.len = len;
  if (!hand_.post()) return false;  // closed: the kernel restarts; the save stays where it is
  handed_ = true;
  core_calls_++;
  pend_job_ = job_;
  pend_what_ = what;
  return true;
}

// The save's next call, handed to the card's core: the block file, the run index, the log, the cap. A step
// that needs no call (a part done) moves on to the next in the same pass.
void Saver::issue_save() {
  if (handed_ || !hand_.free()) return;
  FlightStore& f = rec_.flight();
  char name[48], to[48];
  for (int step = 0; step < 16; step++) {
    switch (job_) {
      case Job::ReaderClose:
        rd_.opened = false;  // the core has it from here: neither a read nor a cancel touches it
        hand_over(CardCall::Op::Close, nullptr, nullptr, 0, "closing a recording being read");
        return;
      case Job::BlocksOpen: {
        // The block file of this boot grows by each save (appended, closed: its size on the card is what the
        // last close left, so a power cut keeps every save before it whole); a new one once it holds kFileBytes.
        pend_fresh_ = file_seq_ == kNoFile || file_size_ >= kFileBytes;
        pend_seq_ = pend_fresh_ ? saved_seq_ : file_seq_;
        file_name(name, sizeof name, boot_, pend_seq_, "krc");
        hand_over(pend_fresh_ ? CardCall::Op::Create : CardCall::Op::Append, name, nullptr, 0,
                  pend_fresh_ ? "creating a block file" : "opening the block file");
        return;
      }
      case Job::BlocksWrite: {
        bool full = save_off_ == 0 && file_size_ + save_size_ >= kFileBytes;  // the rest into the next file
        if (save_seq_ >= save_end_ || full) {
          job_ = Job::BlocksClose;
          continue;
        }
        if (!f.has(save_seq_) || !f.sealed(save_seq_)) {  // overwritten meanwhile: the file ends here
          if (save_off_ != 0) file_seq_ = kNoFile;          // (a block cut short: the next file starts clean)
          save_end_ = save_seq_;
          job_ = Job::BlocksClose;
          continue;
        }
        // the bytes copied into the hand-over now: the ring may reuse the block's RAM while the card writes them
        pend_used_ = f.used(save_seq_);
        pend_n_ = pend_used_ - save_off_ > kChunk ? kChunk : pend_used_ - save_off_;
        mem_copy(hand_.call().data, f.block(save_seq_) + save_off_, pend_n_);
        hand_over(CardCall::Op::Write, nullptr, nullptr, pend_n_, "writing blocks");
        return;
      }
      case Job::BlocksClose:
        hand_over(CardCall::Op::Close, nullptr, nullptr, 0, "closing the block file");
        return;
      case Job::RunsCreate:
        boot_name(name, sizeof name, boot_, "rtm");
        pend_runs_ = rec_.runs_changed();
        runs_off_ = 0;
        hand_over(CardCall::Op::Create, name, nullptr, 0, "creating the run index");
        return;
      case Job::RunsWrite: {
        // the header, then whole Run entries, a chunk at a time
        uint8_t* buf = hand_.call().data;
        uint32_t len = 0;
        if (runs_off_ == 0) {
          RunsHeader h = {kRunsMagic, kRunsVersion, boot_, rec_.runs_kept()};
          mem_copy(buf, &h, sizeof h);
          len = sizeof h;
        }
        uint32_t after = 0, k = 0;
        const Run* r = rec_.run_after(0);
        while (r != nullptr && k < runs_off_) {  // skip what was written
          after = r->id;
          r = rec_.run_after(after);
          k++;
        }
        while (r != nullptr && len + sizeof(Run) <= kChunk) {
          mem_copy(buf + len, r, sizeof(Run));
          len += sizeof(Run);
          runs_off_++;
          r = rec_.run_after(r->id);
        }
        if (len == 0) {
          job_ = Job::RunsClose;
          continue;
        }
        pend_last_ = r == nullptr;
        hand_over(CardCall::Op::Write, nullptr, nullptr, len, "writing the run index");
        return;
      }
      case Job::RunsClose:
        hand_over(CardCall::Op::Close, nullptr, nullptr, 0, "closing the run index");
        return;
      case Job::RunsRemove:
        boot_name(name, sizeof name, boot_, "run");
        hand_over(CardCall::Op::Remove, name, nullptr, 0, "removing the old run index");
        return;
      case Job::RunsRename:
        boot_name(name, sizeof name, boot_, "rtm");
        boot_name(to, sizeof to, boot_, "run");
        hand_over(CardCall::Op::Rename, name, to, 0, "renaming the run index");
        return;
      case Job::LogOpen:
        boot_name(name, sizeof name, boot_, "log");
        hand_over(CardCall::Op::Append, name, nullptr, 0, "opening the log");
        return;
      case Job::LogWrite: {
        uint32_t len = fill_log(hand_.call().data, kChunk);
        if (len == 0) {
          job_ = Job::LogClose;
          continue;
        }
        hand_over(CardCall::Op::Write, nullptr, nullptr, len, "writing the log");
        return;
      }
      case Job::LogClose:
        hand_over(CardCall::Op::Close, nullptr, nullptr, 0, "closing the log");
        return;
      case Job::Cap: {
        int32_t i = oldest_file();
        if (i < 0 || (card_bytes_ <= cap_bytes_ && n_files_ < kMaxFiles)) {
          cap_done_ = true;
          next_save_part();
          if (job_ == Job::None) return;
          continue;
        }
        if ((n_files_ == 1 && files_[i].boot == boot_) ||
            (files_[i].boot == boot_ && files_[i].seq == file_seq_)) {  // never this boot's last file, nor the open one
          cap_done_ = true;
          next_save_part();
          if (job_ == Job::None) return;
          continue;
        }
        pend_file_ = (uint32_t)i;
        file_name(name, sizeof name, files_[i].boot, files_[i].seq, "krc");
        hand_over(CardCall::Op::Remove, name, nullptr, 0, "removing the oldest recording");
        return;
      }
      case Job::MapOpen: {
        uint32_t most = 0;
        if (map_ != nullptr && map_->map_wait()) return;  // (a card that came late: its keeper still has the bytes the file is read into)
        if (map_ == nullptr || map_->map_room(&most) == nullptr) return map_done(0);  // (nobody keeps one, or its keeper waits no longer)
        hand_over(CardCall::Op::Open, kMap, nullptr, 0, "opening the map");
        return;
      }
      case Job::MapName:
        hand_over(CardCall::Op::Rename, kMapNew, kMap, 0, "renaming a map saved and not yet named");
        return;
      case Job::MapRead:
        hand_over(CardCall::Op::Read, nullptr, nullptr, kChunk, "reading the map");
        return;
      case Job::MapReadClose:
        hand_over(CardCall::Op::Close, nullptr, nullptr, 0, "closing the map");
        return;
      case Job::MapCreate:
        hand_over(CardCall::Op::Create, kMapNew, nullptr, 0, "creating the map");
        return;
      case Job::MapWrite: {
        uint32_t n = 0;
        const uint8_t* from = map_->map_to_save(&n);
        if (from == nullptr || n != map_n_ || map_off_ >= map_n_) {  // (all of it written, or there is no more of it to write)
          job_ = Job::MapClose;
          continue;
        }
        const uint32_t len = map_n_ - map_off_ < kChunk ? map_n_ - map_off_ : kChunk;
        mem_copy(hand_.call().data, from + map_off_, len);
        pend_n_ = len;
        hand_over(CardCall::Op::Write, nullptr, nullptr, len, "writing the map");
        return;
      }
      case Job::MapClose:
        hand_over(CardCall::Op::Close, nullptr, nullptr, 0, "closing the map");
        return;
      case Job::MapRemove:
        hand_over(CardCall::Op::Remove, kMap, nullptr, 0, "removing the old map");
        return;
      case Job::MapRename:
        hand_over(CardCall::Op::Rename, kMapNew, kMap, 0, "renaming the map");
        return;
      case Job::MapAsideRemove:
        hand_over(CardCall::Op::Remove, kMapAside, nullptr, 0, "removing the map set aside before");
        return;
      case Job::MapAside:
        hand_over(CardCall::Op::Rename, kMap, kMapAside, 0, "setting the map aside");
        return;
      case Job::MapDropNew:  // (first: alone on the card it would be taken for the map at the next start)
        hand_over(CardCall::Op::Remove, kMapNew, nullptr, 0, "removing a map half saved");
        return;
      case Job::MapDrop:
        hand_over(CardCall::Op::Remove, kMap, nullptr, 0, "removing the map");
        return;
      case Job::Abort:
        hand_over(CardCall::Op::Close, nullptr, nullptr, 0, "closing after a failure");
        return;
      default:
        return;
    }
  }
}

// The card core's result: the save's state moves on (the next call goes out in poll()).
void Saver::complete_save() {
  const CardCall& c = hand_.result();
  RecordCard::Result r = c.result;
  uint32_t us = c.took_us;
  hand_.take();
  handed_ = false;
  const char* what = pend_what_;
  took(us, what);
  if (pend_job_ != job_) {  // cannot happen: one call at a time, the job waits for it
    logf(log_, LogLevel::Error, "card: a result for another job (%s): the save starts again", what);
    file_open_ = true;  // whatever was open is closed first
    job_ = Job::Abort;
    return;
  }
  if (job_ >= Job::MapOpen && job_ <= Job::MapReadClose) return map_read_done(c, r);
  if (r == RecordCard::Result::Missing && (job_ == Job::RunsRemove || job_ == Job::Cap || job_ == Job::MapRemove ||
                                           job_ == Job::MapAsideRemove || job_ == Job::MapAside || job_ == Job::MapDropNew || job_ == Job::MapDrop))
    r = RecordCard::Result::Ok;  // a remove of what is not there
  if (job_ == Job::Abort) {  // the close after a failure: done whatever it says
    job_ = Job::None;
    return;
  }
  bool closing = job_ == Job::BlocksClose || job_ == Job::RunsClose || job_ == Job::LogClose || job_ == Job::MapClose;
  if (closing) file_open_ = false;
  if (job_ == Job::BlocksWrite || job_ == Job::BlocksClose || job_ == Job::RunsWrite || job_ == Job::RunsClose ||
      job_ == Job::RunsRename || job_ == Job::LogWrite || job_ == Job::LogClose)
    writes_++;
  if (r != RecordCard::Result::Ok) {
    if (map_saving()) map_->map_saved(false);
    failure(what);
    return;
  }
  switch (job_) {
    case Job::MapCreate:
      file_open_ = true;
      job_ = Job::MapWrite;
      return;
    case Job::MapWrite:
      map_off_ += pend_n_;
      return;
    case Job::MapClose:
      if (map_off_ < map_n_) {  // (cut short: the old one keeps its place)
        map_->map_saved(false);
        next_save_part();
        return;
      }
      job_ = Job::MapRemove;
      return;
    case Job::MapRemove:
      job_ = Job::MapRename;
      return;
    case Job::MapRename:
      writes_++, map_saves_++;
      map_->map_saved(true);
      next_save_part();
      return;
    case Job::MapAsideRemove:
      job_ = Job::MapAside;
      return;
    case Job::MapDropNew:
      job_ = Job::MapDrop;
      return;
    case Job::MapAside:
    case Job::MapDrop:
      map_->map_filed();
      next_save_part();
      return;
    case Job::ReaderClose:
      next_save_part();
      return;
    case Job::BlocksOpen:
      if (pend_fresh_) {
        file_seq_ = pend_seq_;
        file_size_ = 0;
        add_file(boot_, pend_seq_, 0);
      }
      file_open_ = true;
      job_ = Job::BlocksWrite;
      return;
    case Job::BlocksWrite:
      save_off_ += pend_n_;
      if (save_off_ >= pend_used_) {
        save_size_ += pend_used_;
        save_seq_++;
        save_off_ = 0;
      }
      return;
    case Job::BlocksClose:
      // the file's entry: its size now (the scan's and the cap's count)
      for (uint32_t i = 0; i < n_files_; i++)
        if (files_[i].boot == boot_ && files_[i].seq == file_seq_) {
          card_bytes_ += save_size_;
          files_[i].size += save_size_;
        }
      file_size_ += save_size_;
      count_unfetched();
      saved_seq_ = save_seq_;
      next_save_part();
      return;
    case Job::RunsCreate:
      file_open_ = true;
      runs_saved_ = pend_runs_;
      job_ = Job::RunsWrite;
      return;
    case Job::RunsWrite:
      if (pend_last_) job_ = Job::RunsClose;
      return;
    case Job::RunsClose:
      job_ = Job::RunsRemove;
      return;
    case Job::RunsRemove:
      job_ = Job::RunsRename;
      return;
    case Job::RunsRename:
      next_save_part();
      return;
    case Job::LogOpen:
      file_open_ = true;
      job_ = Job::LogWrite;
      return;
    case Job::LogWrite:
      return;
    case Job::LogClose:
      job_ = Job::None;
      next_save_part();
      return;
    case Job::Cap:
      drop_file(pend_file_);
      return;
    default:
      job_ = Job::None;
      return;
  }
}

void Saver::step_delete() {
  uint64_t t0 = clock_.now_us();
  char name[48];
  bool all = delete_boot_ == 0xFFFFFFFFu;
  for (uint32_t i = 0; i < n_files_; i++) {
    const File& fl = files_[i];
    if (fl.boot == boot_ || (!all && fl.boot != delete_boot_)) continue;
    file_name(name, sizeof name, fl.boot, fl.seq, "krc");
    RecordCard::Result r = card_.remove(name);
    if (r == RecordCard::Result::Missing) r = RecordCard::Result::Ok;
    if (!timed_ok(r, t0, "deleting a recording")) return;
    drop_file(i);
    return;
  }
  for (uint32_t i = 0; i < n_run_boots_ + n_log_boots_; i++) {  // then the boots' .run and .log
    bool run = i < n_run_boots_;
    uint32_t* list = run ? run_boots_ : log_boots_;
    uint32_t* n = run ? &n_run_boots_ : &n_log_boots_;
    uint32_t k = run ? i : i - n_run_boots_;
    uint32_t b = list[k];
    if (b == boot_ || (!all && b != delete_boot_)) continue;
    boot_name(name, sizeof name, b, run ? "run" : "log");
    RecordCard::Result r = card_.remove(name);
    if (r == RecordCard::Result::Missing) r = RecordCard::Result::Ok;
    if (!timed_ok(r, t0, "deleting a run index or log")) return;
    list[k] = list[--*n];
    return;
  }
  uint32_t w = 0;  // the card run table without them
  for (uint32_t i = 0; i < n_card_runs_; i++)
    if (!all && card_runs_[i].boot != delete_boot_) card_runs_[w++] = card_runs_[i];
  n_card_runs_ = w;
  delete_on_ = false;
  logf(log_, LogLevel::Info, "card: deleted the recordings of %s", all ? "every earlier boot" : "one boot");
}

// ---- the bench --------------------------------------------------------------------------

bool Saver::start_bench(uint16_t count, BenchSink& sink, bool limp, const char** why) {
  if (count == 0 || count > 256) *why = "count: 1..256";
  else if (!scanned()) *why = "no card (or it did not mount)";
  else if (!limp) *why = "the body is not limp: kilo posture rest, or switch the servos off";
  else if (job_ != Job::None || rd_.on || bench_.on) *why = "the card is busy (a save or a download)";
  else *why = nullptr;
  if (*why != nullptr) return false;
  bench_ = {};
  bench_.on = true;
  bench_.sink = &sink;
  bench_.count = count;
  bench_.min_us = 0xFFFFFFFFu;
  job_ = Job::BenchCreate;
  return true;
}

void Saver::bench_report(uint32_t size, uint8_t error) {
  kilo_host_bench_result_t r;
  mem_zero(&r, sizeof r);
  r.write_bytes = size;
  r.error = error;
  if (size != 0) {
    r.count = (uint16_t)bench_.done;
    r.min_us = bench_.done ? bench_.min_us : 0;
    r.max_us = bench_.max_us;
    r.mean_us = bench_.done ? (uint32_t)(bench_.sum_us / bench_.done) : 0;
    r.sync_us = bench_.sync_us;
    logf(log_, LogLevel::Info, "card bench: %u writes of %u B: min %u mean %u max %u us, sync %u us",
         (unsigned)r.count, (unsigned)size, (unsigned)r.min_us, (unsigned)r.mean_us, (unsigned)r.max_us,
         (unsigned)r.sync_us);
  } else {
    r.close_us = bench_.close_us;
    r.remove_us = bench_.sync_us;  // the remove's time (kept in sync_us at the end)
    logf(log_, error ? LogLevel::Warn : LogLevel::Info, "card bench: close %u us, delete %u us%s",
         (unsigned)r.close_us, (unsigned)r.remove_us, error ? ": stopped" : "");
  }
  if (bench_.sink != nullptr) bench_.sink->bench_result(r);
}

void Saver::step_bench(bool limp) {
  if (!limp && job_ != Job::BenchClose && job_ != Job::BenchRemove) {
    if (file_open_) {
      card_.close();
      file_open_ = false;
    }
    bench_report(0, 2);  // the body moved
    job_ = Job::BenchRemove;
    bench_.sink = nullptr;
    return;
  }
  uint64_t t0 = clock_.now_us();
  RecordCard::Result r;
  switch (job_) {
    case Job::BenchCreate:
      r = card_.create(kBench);
      timed(t0, "bench: create");
      if (r != RecordCard::Result::Ok) {
        bench_report(0, 1);
        bench_.on = false;
        job_ = Job::None;
        return;
      }
      file_open_ = true;
      job_ = Job::BenchWrite;
      return;
    case Job::BenchWrite: {
      uint32_t size = kBenchSize[bench_.size_i];
      static uint8_t pattern[16384];
      pattern[bench_.done & 0x3FFFu] = (uint8_t)bench_.done;
      r = card_.write(pattern, size);
      uint32_t dt = (uint32_t)(clock_.now_us() - t0);
      writes_++;
      if (dt > write_max_us_) {
        write_max_us_ = dt;
        write_max_what_ = "bench: write";
      }
      if (r != RecordCard::Result::Ok) {
        card_.close();
        file_open_ = false;
        bench_report(size, 1);
        bench_report(0, 1);
        job_ = Job::BenchRemove;
        bench_.sink = nullptr;
        return;
      }
      bench_.done++;
      bench_.sum_us += dt;
      if (dt < bench_.min_us) bench_.min_us = dt;
      if (dt > bench_.max_us) bench_.max_us = dt;
      if (bench_.done >= bench_.count) job_ = Job::BenchSync;
      return;
    }
    case Job::BenchSync:
      r = card_.sync();
      bench_.sync_us = (uint32_t)(clock_.now_us() - t0);
      bench_report(kBenchSize[bench_.size_i], r == RecordCard::Result::Ok ? 0 : 1);
      bench_.done = 0;
      bench_.sum_us = 0;
      bench_.max_us = 0;
      bench_.min_us = 0xFFFFFFFFu;
      if (++bench_.size_i >= kBenchSizes || r != RecordCard::Result::Ok) job_ = Job::BenchClose;
      else job_ = Job::BenchWrite;
      return;
    case Job::BenchClose:
      if (file_open_) card_.close();
      file_open_ = false;
      bench_.close_us = (uint32_t)(clock_.now_us() - t0);
      job_ = Job::BenchRemove;
      return;
    case Job::BenchRemove:
      card_.remove(kBench);
      bench_.sync_us = (uint32_t)(clock_.now_us() - t0);
      if (bench_.sink != nullptr) bench_report(0, 0);
      bench_.on = false;
      job_ = Job::None;
      return;
    default:
      bench_.on = false;
      job_ = Job::None;
      return;
  }
}

// ---- reading back -----------------------------------------------------------------------

bool Saver::read_blocks(uint32_t boot, uint64_t from_us, uint64_t to_us, uint32_t below_seq, uint32_t owner) {
  if (rd_.on || !scanned()) return false;
  uint32_t first = n_files_;
  for (uint32_t i = 0; i < n_files_; i++)
    if (files_[i].boot == boot && (boot != boot_ || files_[i].seq < below_seq)) {
      first = i;
      break;
    }
  if (first == n_files_) return false;
  rd_ = {};
  rd_.on = true;
  rd_.owner = owner;
  rd_.boot = boot;
  rd_.from_us = from_us;
  rd_.to_us = to_us;
  rd_.below_seq = boot == boot_ ? below_seq : 0xFFFFFFFFu;
  rd_.file = first;
  rd_.last_seq = 0xFFFFFFFFu;
  return true;
}

bool Saver::read_log(uint32_t boot, uint32_t owner) {
  if (rd_.on || !scanned()) return false;
  bool have = false;
  for (uint32_t i = 0; i < n_log_boots_; i++) have = have || log_boots_[i] == boot;
  if (!have && boot != boot_) return false;
  rd_ = {};
  rd_.on = true;
  rd_.log = true;
  rd_.owner = owner;
  rd_.boot = boot;
  return true;
}

bool Saver::read_file(const char* name, uint32_t owner) {
  if (rd_.on || !scanned()) return false;
  rd_ = {};
  rd_.on = true;
  rd_.log = true;
  rd_.name = name;
  rd_.owner = owner;
  return true;
}

void Saver::read_cancel(uint32_t owner) {
  if (!rd_.on || rd_.owner != owner) return;
  if (rd_.opened) card_.close();
  rd_.on = false;
}

bool Saver::rd_open(uint32_t file_seq) {
  char name[48];
  if (rd_.opened) card_.close();
  rd_.opened = false;
  uint64_t t0 = clock_.now_us();
  if (rd_.log && rd_.name != nullptr) format(name, sizeof name, "%s", rd_.name);
  else if (rd_.log) boot_name(name, sizeof name, rd_.boot, "log");
  else file_name(name, sizeof name, rd_.boot, file_seq, "krc");
  RecordCard::Result r = card_.open(name);
  timed(t0, "opening a recording");
  if (r != RecordCard::Result::Ok) return false;
  rd_.opened = true;
  rd_.open_seq = file_seq;
  return true;
}

bool Saver::rd_next_file() {
  for (uint32_t i = rd_.file + 1; i < n_files_; i++)
    if (files_[i].boot == rd_.boot) {
      rd_.file = i;
      rd_.off = 0;
      return true;
    }
  rd_.done_files = true;
  return false;
}

int32_t Saver::read(uint32_t owner, uint8_t* out, uint32_t n) {
  if (!rd_.on || rd_.owner != owner) return -1;
  if (!safe_ || file_open_ || handed_ || job_ != Job::None) return -2;  // not safe, or a save or the bench has the card
  int32_t r = rd_step(out, n);
  if (r == 0 || r == -1) {
    if (rd_.opened) card_.close();
    rd_.opened = false;
    rd_.on = false;
  }
  return r;
}

int32_t Saver::rd_step(uint8_t* out, uint32_t n) {
  Reader& d = rd_;
  if (d.log) {
    if (!d.opened) return rd_open(0) && card_.seek(d.off) == RecordCard::Result::Ok ? -2 : -1;
    int32_t got = card_.read(out, n);
    if (got > 0) d.off += (uint32_t)got;
    return got < 0 ? -1 : got;
  }
  if (d.streaming) {
    if (!d.opened || d.open_seq != d.s_file_seq) return rd_open(d.s_file_seq) ? -2 : -1;
    if (card_.seek(d.s_off + d.s_pos) != RecordCard::Result::Ok) return -1;
    uint32_t want = d.s_used - d.s_pos < n ? d.s_used - d.s_pos : n;
    int32_t got = card_.read(out, want);
    if (got <= 0) return -1;
    d.s_pos += (uint32_t)got;
    if (d.s_pos >= d.s_used) {
      d.streaming = false;
      d.last_seq = d.s_seq;
    }
    return got;
  }
  // the next header decides about the pending block
  if (d.lost) return -1;
  bool have_next = false;
  kilo_record_block_header_t h = {};
  uint32_t h_file_seq = 0, h_off = 0;
  if (!d.done_files) {
    uint32_t fs = files_[d.file].seq;
    if (!d.opened || d.open_seq != fs) return rd_open(fs) ? -2 : -1;
    uint64_t t0 = clock_.now_us();
    int32_t got = -1;
    if (card_.seek(d.off) == RecordCard::Result::Ok) got = card_.read((uint8_t*)&h, sizeof h);
    timed(t0, "reading a recording");
    if (got != (int32_t)sizeof h || h.magic != kBlockMagic || h.used < kBlockHeader || h.used > kBlockBytes) {
      rd_next_file();
      return -2;
    }
    if (h.seq >= d.below_seq) {
      d.done_files = true;  // the rest is in RAM
    } else {
      have_next = true;
      h_file_seq = fs;
      h_off = d.off;
      d.off += h.used;
    }
  }
  uint64_t ht0 = ((uint64_t)h.t0_us_hi << 32) | h.t0_us_lo;
  bool next_known = have_next || (d.done_files && h.magic == kBlockMagic);
  if (d.pend) {
    bool covers = d.pend_t0 <= d.to_us && (d.pend_t0 >= d.from_us || !next_known || ht0 > d.from_us);
    if (d.pend_t0 > d.to_us) {  // past the range: done
      d.pend = false;
      return 0;
    }
    d.pend = false;
    if (covers) {
      d.streaming = true;
      d.s_file_seq = d.pend_file_seq;
      d.s_off = d.pend_off;
      d.s_used = d.pend_used;
      d.s_pos = 0;
      d.s_seq = d.pend_seq;
    }
  }
  if (have_next) {
    d.pend = true;
    d.pend_seq = h.seq;
    d.pend_file_seq = h_file_seq;
    d.pend_off = h_off;
    d.pend_used = h.used;
    d.pend_t0 = ht0;
    return -2;
  }
  if (d.done_files && !d.streaming) return 0;
  return -2;
}

}  // namespace record
}  // namespace kilo
