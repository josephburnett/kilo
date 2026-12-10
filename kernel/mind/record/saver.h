// saver: the flight recorder onto the SD card, so a power-off loses about a
// second of what he did while he is not moving, and the move under way while
// he is. Files in kilorec/ on the
// card's FAT partition:
//   bBBBBB-sSSSSSSS.krc  blocks of boot B from block S on, back to back. The
//                        file is appended to at every save and closed (its
//                        size on the card) after each one, so a power cut
//                        leaves it as the last save closed it; a new file
//                        after kFileBytes
//   bBBBBB.run           boot B's run index (Run structs; written as .rtm,
//                        the old one removed, then renamed)
//   bBBBBB.log           boot B's log history, "t_ms L text" a line, and the
//                        session metrics ("t_ms M ...") at most once a
//                        minute and after each run, appended
//   SAVE_ON              saving is on (REC_SAVE 1 makes it, 0 removes it)
// Boot numbers: one more than the highest on the card, found when the card
// is first read (the scan); until then blocks carry boot 0.
//
// The card stalls the loop while it works (the SD driver busy-waits;
// measured 29-34 ms a call after a run save, 95.6 ms the slowest: the card's
// own time, which no smaller write would cut), so:
// - nothing touches the card unless poll() is told it is safe (the Mind:
//   nothing streams to the body, no walk, trick, move or measurement, no
//   update or flash, quiet for 0.2 s): a quiet pass, where a stall
//   eats no POSE look-ahead (util/pass_watch.h);
// - one card call a pass, writes of at most KILO_HOST_RECORD_WRITE_CHUNK;
// - every call is timed: the slowest is kept with its name, and one slower
//   than KILO_HOST_RECORD_SLOW_WRITE_MS is a warning (one every 10 s at most).
// When: once a second while there is anything new (the open block sealed
// for it), at once after a run ends, and at REC_SAVE 2. A save writes the
// unsaved blocks, the run index if it changed, the new log lines (the
// metrics with them once a minute and after a run), then deletes the oldest
// files while the card holds more than KILO_HOST_RECORD_CARD_CAP_MB.
//
// Never silent in the log; no eye signal: the
// person next to him can do nothing about it then:
// - a card call that fails: a warning, troubles() counts it (the card:
//   metrics line), and the save is tried again after kRetryUs,
//   doubling to kRetryMaxUs, for as long as it takes;
// - nothing saved for kBehindUs (kBehindMovingUs while a move streams, which
//   the save waits for by design) with data waiting: BEHIND, a warning that
//   says why (no card, failing, no safe moment and what the Mind is busy
//   with, a save that cannot finish), troubles() again, and again every
//   kBehindRepeatUs while it lasts; a line when it is over.
//
// Reading back (the host server's fetch of an earlier boot, or of this
// boot's blocks the RAM ring no longer has, or a saved log, or a file at the
// card's top such as body-result.txt): one reader at a
// time, a card call a pass, only when it is safe and no save has a file open.
#ifndef KILO_MIND_RECORD_SAVER_H
#define KILO_MIND_RECORD_SAVER_H
#include <stdint.h>
#include "platform.h"
#include "proto/kilo_protocol.h"
#include "record/recorder.h"
#include "util/logring.h"

namespace kilo {
namespace record {

// The METRICS lines (the Mind), saved with the log.
class MetricsSource {
 public:
  virtual uint32_t metric_lines() = 0;
  virtual void metric_line(uint32_t i, char* out, uint32_t n) = 0;

 protected:
  ~MetricsSource() = default;
};

// Where REC_BENCH's results go (the host server, to the client that asked).
class BenchSink {
 public:
  virtual void bench_result(const kilo_host_bench_result_t& r) = 0;

 protected:
  ~BenchSink() = default;
};

// An earlier boot's run, from its .run file.
struct CardRun {
  uint32_t boot;
  Run run;  // run.id: that boot's id
};

class Saver {
 public:
  static constexpr uint32_t kChunk = KILO_HOST_RECORD_WRITE_CHUNK;
  static constexpr uint64_t kSlowUs = KILO_HOST_RECORD_SLOW_WRITE_MS * 1000ull;
  static constexpr uint64_t kCapBytes = (uint64_t)KILO_HOST_RECORD_CARD_CAP_MB << 20;
  static constexpr uint32_t kMaxFiles = 1024;
  static constexpr uint32_t kMaxCardRuns = 256;
  static constexpr uint32_t kFileBytes = 1u << 20;      // a block file grows to about this, then the next
  static constexpr uint64_t kSaveEveryUs = 1000000ull;  // anything new: saved this often (the loss's bound)
  static constexpr uint64_t kMetricsEveryUs = 60000000ull;  // the metrics into the log this often (and after a run)
  static constexpr uint64_t kRetryUs = 2000000ull;      // a failed card call: the save again after this ...
  static constexpr uint64_t kRetryMaxUs = 60000000ull;  // ... doubling up to this, for as long as it takes
  static constexpr uint64_t kSlowSayUs = 10000000ull;   // a slow call's warning at most this often
  static constexpr uint64_t kBehindUs = 30000000ull;    // nothing saved this long with data waiting: BEHIND
  static constexpr uint64_t kBehindMovingUs = 120000000ull;  // ... while a move streams (the save waits for it)
  static constexpr uint64_t kBehindRepeatUs = 60000000ull;   // BEHIND said again this often while it lasts
  static constexpr uint32_t kBenchSizes = 3;          // 512 B, 4 KB, 16 KB a write

  // What the Mind says about this pass.
  struct Moment {
    bool safe;          // the card may stall this pass (a quiet one)
    bool moving;        // a walk, trick, move or measurement streams: the save waits for it by design
    bool limp;          // the body is limp or off (the bench needs it)
    const char* busy;   // when not safe: what with ("a walk", ...), for the BEHIND warning
  };

  Saver(Clock& clock, Log& log, Recorder& recorder, LogRing& ring, RecordCard& card, bool save_on);
  void set_metrics(MetricsSource* m) { metrics_ = m; }
  // The card's cap (the tests; KILO_HOST_RECORD_CARD_CAP_MB otherwise).
  void set_cap(uint64_t bytes) { cap_bytes_ = bytes; }

  // One pass: at most one card call, only when m.safe.
  void poll(const Moment& m);

  // REC_SAVE: 0 off, 1 on (SAVE_ON written at the next safe moment), 2 now.
  void set_mode(uint8_t mode);
  // REC_BENCH: false (and *why) if it cannot start now.
  bool start_bench(uint16_t count, BenchSink& sink, bool limp, const char** why);
  bool bench_running() const { return bench_.on; }
  // REC_DELETE (0xFFFFFFFF: every earlier boot): the files go at the next safe moments.
  bool request_delete(uint32_t boot, uint32_t* files);

  // ---- reading back ----
  // Start reading boot's blocks whose time overlaps [from_us, to_us] (for
  // this boot: only blocks below below_seq, the rest is in RAM), or its
  // log. False if there is nothing on the card for it, or a reader runs.
  bool read_blocks(uint32_t boot, uint64_t from_us, uint64_t to_us, uint32_t below_seq, uint32_t owner);
  bool read_log(uint32_t boot, uint32_t owner);
  // Or a file at the card's top as it is (name: a constant, e.g. body-result.txt).
  bool read_file(const char* name, uint32_t owner);
  // Up to n bytes into out: the count; 0 at the end (the reader closes);
  // -1 failed (closed); -2 nothing this pass (wait). Only the owner reads.
  int32_t read(uint32_t owner, uint8_t* out, uint32_t n);
  void read_cancel(uint32_t owner);
  bool reading() const { return rd_.on; }
  // The last block seq the reader sent (this boot: where RAM takes over).
  uint32_t read_last_seq() const { return rd_.last_seq; }

  // ---- the card's runs of earlier boots ----
  uint32_t card_runs() const { return n_card_runs_; }
  const CardRun& card_run(uint32_t i) const { return card_runs_[i]; }
  // This boot's blocks below this seq are on the card.
  uint32_t saved_seq() const { return saved_seq_; }
  bool has_card_blocks(uint32_t boot) const;

  void fill_status(kilo_host_rec_status_t& s) const;
  uint8_t state() const;
  bool scanned() const { return phase_ != Phase::Scan && phase_ != Phase::NoCard; }
  uint32_t boot() const { return boot_; }
  uint32_t writes() const { return writes_; }
  // Saves that put a run's end on the card (its post-roll included).
  uint32_t run_saves() const { return run_saves_; }
  uint32_t write_max_us() const { return write_max_us_; }
  const char* write_max_what() const { return write_max_what_; }  // that card call ("" before the first)
  uint32_t slow_writes() const { return slow_; }
  uint32_t errors() const { return errors_; }
  // Failed card calls and BEHIND warnings (each repeat too): the card: metrics line's troubles=.
  uint32_t troubles() const { return troubles_; }
  bool behind() const { return behind_; }
  // The longest stretch with data waiting and nothing saved, whole seconds (moves included).
  uint32_t behind_max_s() const { return (uint32_t)(behind_max_us_ / 1000000u); }
  uint64_t card_bytes() const { return card_bytes_; }
  uint32_t files() const { return n_files_; }
  bool save_on() const { return save_on_; }

 private:
  enum class Phase : uint8_t { NoCard, Scan, Idle };
  enum class Job : uint8_t {
    None, ScanDir, ScanList, ScanClean, ScanRuns,
    BlocksOpen, BlocksWrite, BlocksClose,
    RunsCreate, RunsWrite, RunsClose, RunsRemove, RunsRename,
    LogOpen, LogWrite, LogClose, Cap, Flag, Delete,
    BenchCreate, BenchWrite, BenchSync, BenchClose, BenchRemove,
  };
  struct File {
    uint32_t boot, seq, size;
  };

  bool timed_ok(RecordCard::Result r, uint64_t t0, const char* what);
  void timed(uint64_t t0, const char* what);
  void failure(const char* what);
  void step_scan();
  void step_save();
  void step_bench(bool limp);
  void step_delete();
  bool want_save(uint64_t now) const;
  bool data_waiting() const;
  uint32_t unsaved_bytes() const;
  void watch_behind(const Moment& m, uint64_t now);
  void saved_ok(uint64_t now);
  void begin_save();
  void next_save_part();
  void add_file(uint32_t boot, uint32_t seq, uint32_t size);
  void drop_file(uint32_t i);
  int32_t oldest_file() const;
  void file_name(char* out, uint32_t n, uint32_t boot, uint32_t seq, const char* ext) const;
  void boot_name(char* out, uint32_t n, uint32_t boot, const char* ext) const;
  uint32_t fill_log(uint8_t* buf, uint32_t n);
  void bench_report(uint32_t size, uint8_t error);

  Clock& clock_;
  Log& log_;
  Recorder& rec_;
  LogRing& ring_;
  RecordCard& card_;
  MetricsSource* metrics_ = nullptr;

  Phase phase_ = Phase::NoCard;
  Job job_ = Job::None;
  bool save_on_;
  bool flag_file_ = false;     // SAVE_ON is on the card
  bool flag_dirty_ = false;    // save_on_ changed: SAVE_ON to be written or removed
  bool save_now_ = false;
  uint32_t boot_ = 0;
  uint64_t last_save_us_ = 0;
  uint64_t last_run_saved_us_ = 0;
  uint64_t last_metrics_us_ = 0;
  uint64_t backoff_until_ = 0;
  uint64_t backoff_us_ = 0;
  uint32_t failures_ = 0;                   // in a row
  uint32_t writes_ = 0, write_max_us_ = 0, slow_ = 0, errors_ = 0;
  uint64_t slow_said_us_ = 0;
  bool slow_said_ = false;
  uint32_t troubles_ = 0;
  uint64_t ok_us_ = 0;                      // nothing waited unsaved at this time (a save ended, or no data)
  bool behind_ = false;
  uint64_t behind_said_us_ = 0;
  uint64_t behind_max_us_ = 0;
  const char* write_max_what_ = "";
  uint32_t run_saves_ = 0;
  bool file_open_ = false;
  bool safe_ = false;          // the last poll()'s: reads wait for it too

  File files_[kMaxFiles] = {};
  uint32_t n_files_ = 0;
  uint64_t card_bytes_ = 0;
  uint64_t cap_bytes_ = kCapBytes;
  CardRun card_runs_[kMaxCardRuns] = {};
  uint32_t n_card_runs_ = 0;

  // the scan
  char clean_[16][40] = {};
  uint32_t n_clean_ = 0;
  uint32_t run_boots_[64] = {};
  uint32_t n_run_boots_ = 0, run_boot_i_ = 0;
  uint32_t log_boots_[64] = {};
  uint32_t n_log_boots_ = 0;
  uint32_t scan_off_ = 0;

  // a save
  static constexpr uint32_t kNoFile = 0xFFFFFFFFu;
  uint32_t saved_seq_ = 0;
  uint32_t save_end_ = 0;                   // blocks [saved_seq_, end) into the block file in this save
  uint32_t save_seq_ = 0, save_off_ = 0;    // where the write is
  uint32_t save_size_ = 0;                  // bytes of whole blocks written in this save
  uint32_t file_seq_ = kNoFile;             // the block file appended to: its first seq (kNoFile: a new one next)
  uint32_t file_size_ = 0;                  // ... its size on the card (as the last close left it)
  uint32_t runs_saved_ = 0xFFFFFFFFu;       // rec_.runs_changed() at the last run index written
  uint32_t runs_off_ = 0;
  uint32_t log_seq_ = 0;                    // the next history line to append
  bool metrics_due_ = false;
  uint32_t delete_boot_ = 0;
  bool delete_on_ = false;
  uint8_t buf_[kChunk] = {};
  uint32_t buf_len_ = 0, buf_off_ = 0;

  // the bench
  struct Bench {
    bool on;
    BenchSink* sink;
    uint16_t count;
    uint32_t size_i, done;
    uint32_t min_us, max_us;
    uint64_t sum_us;
    uint32_t sync_us, close_us;
  } bench_ = {};

  // the reader
  struct Reader {
    bool on, log;           // log: one file as it is (the boot's log, or name)
    const char* name;       // that file when not the boot's log
    uint32_t owner, boot;
    uint64_t from_us, to_us;
    uint32_t below_seq;
    uint32_t file;          // index into files_ order (by seq) of the boot
    uint32_t file_seq;      // the open file's first seq (0xFFFFFFFF: none open)
    uint32_t off;           // the next header's offset in it
    bool pend;              // a block waits for the next header's t0 to decide
    uint32_t pend_seq, pend_file_seq, pend_off, pend_used;
    uint64_t pend_t0;
    bool streaming;         // sending the chosen block
    uint32_t s_file_seq, s_off, s_used, s_pos, s_seq;
    bool opened;            // the card file of s_/off is open
    uint32_t open_seq;
    uint32_t last_seq;
    bool done_files;
  } rd_ = {};
  bool rd_next_file();
  int32_t rd_step(uint8_t* out, uint32_t n);
  bool rd_open(uint32_t file_seq);
};

}  // namespace record
}  // namespace kilo

#endif
