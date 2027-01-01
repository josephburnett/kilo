// saver: the flight recorder onto the SD card, so a power-off loses about a
// second of what he did, moving or not. Files in kilorec/ on the card's FAT
// partition:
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
//   (kilomap/map.kmap    his map (map/store.h): no recording. It is read once, after the scan and after the first save
//                        (so that this boot's recording and log are on the card, saying the map is next: a start
//                        that ends in the map leaves that), by the card's core as a save's calls are, moving or not, and
//                        handed to whoever keeps the map (MapStore); written as map.new, the old one removed, then renamed, when that one has a map
//                        to save (a start that finds map.new alone, the power gone between the two, renames it then); a file
//                        he would not load is renamed map.aside; forgetting the map removes it)
//   bN.known             the laptop's: every boot up to N is in the repository
//                        (tools/kilo/cli_card.py). The files of later boots
//                        are nobody's but the card's yet: unfetched_pct() of
//                        the recordings' share is theirs, and the pictures
//                        give way before the body's records of such a boot
//                        would be deleted for room (Recorder::admit)
// Saving is always on: nothing on the card switches it (a card is
// disposable; a fresh one written from the repository is the same Kilo).
// Boot numbers: one more than the highest on the card, found when the card
// is first read (the scan); until then blocks carry boot 0.
//
// A card call takes the card's own time (on the Pi 29-34 ms after a run
// save, 46-96 ms the slowest; the bench: 1 ms for 512 B, 8 ms for 4 KB, 33 ms
// for 16 KB, the time growing with the bytes), longer than the 60 ms the
// board plays ahead. So a save's calls are not made by the loop: each is
// handed to the card's own core (record/card_hand.h: on the Pi core 1) and
// its result taken in a later pass. The loop only copies the bytes of a
// write into the hand-over (at most kChunk) and never waits; a save goes on
// during walks and tricks. One call at a time; a save is a chain of them:
// - when: once a second while there is anything new (the open block sealed
//   for it, so what is recorded up to then goes with it), at once after a
//   run ends, and at REC_SAVE;
// - what: the unsaved blocks, the run index if it changed, the new log lines
//   (the metrics with them once a minute and after a run), then the oldest
//   files deleted while the recordings hold more than their share of the card
//   (its partition less KILO_HOST_RECORD_CARD_RESERVE_MB);
// - not while another user has the card (Moment::card_free: a kernel
//   update, a body flash); a call already handed over ends first.
// What the loop still does itself, only in a quiet pass (Moment::safe:
// nothing streams to the body or moves, for 0.2 s; util/pass_watch.h) and
// only while no call is with the card's core: the first ready() (it mounts
// the card), the scan of kilorec/, a laptop's read-back, a delete and the
// bench. Every call is timed: the slowest is kept with its name (and the
// slowest the loop made itself, apart), and one slower than
// KILO_HOST_RECORD_SLOW_WRITE_MS is a warning (one every 10 s at most).
//
// Never silent in the log; no eye signal: the
// person next to him can do nothing about it then:
// (each is a CARD record, and the log's line of it)
// - a card call that fails: troubles() counts it (the card:
//   metrics line), the file it had open closed, and the save tried again
//   after kRetryUs, doubling to kRetryMaxUs, for as long as it takes;
// - nothing saved for kBehindUs with data waiting: BEHIND, which
//   says why (no card, failing, the card taken and by what, a call that does
//   not end, a save that cannot finish), troubles() again, and again every
//   kBehindRepeatUs while it lasts; a line when it is over. behind_max_s()
//   (the metrics' unsaved_max_s) is the longest stretch with data waiting.
//
// Reading back (the host server's fetch of an earlier boot, or of this
// boot's blocks the RAM ring no longer has, or a saved log, or a file at the
// card's top such as body-result.txt): one reader at a time, a card call a
// pass on the loop, only when it is safe and no save has a file open.
#ifndef KILO_MIND_RECORD_SAVER_H
#define KILO_MIND_RECORD_SAVER_H
#include <stdint.h>
#include "platform.h"
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"
#include "record/card_hand.h"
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

constexpr const char* kMapFile = "kilomap/map.kmap";  // his map on the card

// Who keeps the map (the Mind, for the estimator's worker: map/worker.h): the saver reads the card's file for it at the
// start and writes it when asked. The saver knows nothing of what is in it.
class MapStore {
 public:
  // Where the card's file is read to at the start (most: its room), and that it is there: n bytes (0: the card has none, or
  // one too large to be his).
  virtual uint8_t* map_room(uint32_t* most) = 0;
  // unread: the card has a file and it could not be opened or read whole (n 0): its keeper sets it aside, as it does one
  // he does not load, so that no map of this boot is saved over a file nobody has read.
  virtual void map_read(uint32_t n, bool unread = false) = 0;
  // The file is not to be read into that room yet (its keeper still has the bytes): asked again at the next pass.
  virtual bool map_wait() { return false; }
  // A map to save (null: none): it stays as it is until map_saved() says how that went (false: the card did not take
  // it, and it is tried again as every save is; or map_to_save() had it no longer, and nothing of it took the old one's place).
  virtual const uint8_t* map_to_save(uint32_t* n) = 0;
  virtual void map_saved(bool ok) = 0;
  // What is to be done with the card's file, asked until it is done (map_filed()): nothing, set aside, or removed.
  enum class File : uint8_t { Keep, Aside, Remove };
  virtual File map_file() = 0;
  virtual void map_filed() = 0;

 protected:
  ~MapStore() = default;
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
  static constexpr uint32_t kFileBytes = (uint32_t)(((uint64_t)KILO_HOST_RECORD_CARD_MAX_MB << 20) / kMaxFiles);      // a block file grows to about this, then the next
  static constexpr uint64_t kSaveEveryUs = 1000000ull;  // anything new: saved this often (the loss's bound)
  static constexpr uint64_t kMetricsEveryUs = 60000000ull;  // the metrics into the log this often (and after a run)
  static constexpr uint64_t kRetryUs = 2000000ull;      // a failed card call: the save again after this ...
  static constexpr uint64_t kRetryMaxUs = 60000000ull;  // ... doubling up to this, for as long as it takes
  static constexpr uint64_t kSlowSayUs = 10000000ull;   // a slow call's warning at most this often
  static constexpr uint64_t kBehindUs = 30000000ull;    // nothing saved this long with data waiting: BEHIND
  static constexpr uint64_t kBehindRepeatUs = 60000000ull;   // BEHIND said again this often while it lasts
  static constexpr uint32_t kBenchSizes = 3;          // 512 B, 4 KB, 16 KB a write

  // What the Mind says about this pass.
  struct Moment {
    bool safe;          // a quiet pass: the loop may make a card call itself (the scan, a read-back, a delete, the bench)
    bool card_free;     // no other user has the card: a save's call may be handed to the card's core
    bool limp;          // the body is limp or off (the bench needs it)
    const char* busy;   // when not safe: what with ("a walk", ...), for the BEHIND warning
    const char* taken;  // when not card_free: by what ("a kernel update", ...)
  };

  // card: the loop's calls; hand: the save's calls, run by the card's core on the same card.
  Saver(Clock& clock, Log& log, Recorder& recorder, LogRing& ring, RecordCard& card, CardHand& hand);
  void set_metrics(MetricsSource* m) { metrics_ = m; }
  void set_map(MapStore* m) { map_ = m; }
  uint32_t map_saves() const { return map_saves_; }
  // The recordings' share of the card (the tests; otherwise from its size, when it is first read).
  void set_cap(uint64_t bytes) {
    cap_bytes_ = bytes;
    cap_set_ = true;
    count_unfetched();
  }
  uint64_t cap() const { return cap_bytes_; }
  // How much of it boots nobody has fetched take, this one too, in percent.
  uint32_t unfetched_pct() const { return unfetched_pct_; }

  // One pass: the result of the call the card's core has finished taken, the
  // next one handed over; or at most one card call of the loop's own, only when m.safe.
  void poll(const Moment& m);

  // REC_SAVE: a save now, not at the next second.
  void save_now() { save_now_ = true; }
  // REC_BENCH: false (and *why) if it cannot start now.
  bool start_bench(uint16_t count, BenchSink& sink, bool limp, const char** why);
  bool bench_running() const { return bench_.on; }
  // REC_DELETE (0xFFFFFFFF: every earlier boot): the files go at the next safe moments.
  bool request_delete(uint32_t boot, uint32_t* files);

  // ---- reading back ----
  // Start reading boot's blocks whose time overlaps [from_us, to_us] (for
  // this boot: only blocks below below_seq), or its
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
  // The recordings are listed and the map's file is still to be read: whoever keeps the map hears of it (map_read()).
  bool map_due() const { return map_due_; }
  // No card has been there, or none that can be read, for [loops.map] no_card_s of asking; or its recordings are listed and it has
  // not given the map for as long (no save gets through, something else has the card): nobody waits for it any longer. (One that
  // comes later is still scanned and saved to, and its map read then.)
  bool no_card() const {
    const uint64_t now = clock_.now_us(), most = (uint64_t)(kSpec.loops.map.no_card_s * 1e6);
    return (!scanned() && no_card_us_ != 0 && now - no_card_us_ >= most) || (map_due_ && now - map_due_us_ >= most);
  }
  // The map is on its way to the card: what map_to_save() gave is being written, or takes the old one's place.
  bool map_saving() const { return job_ >= Job::MapCreate && job_ <= Job::MapRename; }
  uint32_t boot() const { return boot_; }
  uint32_t writes() const { return writes_; }
  // Saves that put a run's end on the card (its post-roll included).
  uint32_t run_saves() const { return run_saves_; }
  uint32_t write_max_us() const { return write_max_us_; }
  const char* write_max_what() const { return write_max_what_; }  // that card call ("" before the first)
  // The card calls the loop made itself (the scan, read-backs, deletes, the bench) and the slowest of them:
  // the loop's own stall for the card. A save's calls are the card core's.
  uint32_t loop_calls() const { return loop_calls_; }
  uint32_t loop_max_us() const { return loop_max_us_; }
  // Calls handed to the card's core, and one is there now.
  uint32_t core_calls() const { return core_calls_; }
  bool handed() const { return handed_; }
  uint32_t slow_writes() const { return slow_; }
  uint32_t errors() const { return errors_; }
  // Failed card calls and BEHIND warnings (each repeat too): the card: metrics line's troubles=.
  uint32_t troubles() const { return troubles_; }
  bool behind() const { return behind_; }
  // The longest stretch with data waiting and nothing saved, whole seconds (moves included).
  uint32_t behind_max_s() const { return (uint32_t)(behind_max_us_ / 1000000u); }
  uint64_t card_bytes() const { return card_bytes_; }
  uint32_t files() const { return n_files_; }

 private:
  enum class Phase : uint8_t { NoCard, Scan, Idle };
  enum class Job : uint8_t {
    None, ScanDir, ScanList, ScanClean, ScanRuns,
    ReaderClose, BlocksOpen, BlocksWrite, BlocksClose,
    RunsCreate, RunsWrite, RunsClose, RunsRemove, RunsRename,
    LogOpen, LogWrite, LogClose, Cap, Abort,  // a save's: the card core's calls
    MapCreate, MapWrite, MapClose, MapRemove, MapRename, MapAsideRemove, MapAside, MapDropNew, MapDrop,  // ... the map's file
    MapOpen, MapName, MapRead, MapReadClose,  // ... and its reading at the start
    BenchCreate, BenchWrite, BenchSync, BenchClose, BenchRemove,
  };
  struct File {
    uint32_t boot, seq, size;
  };

  bool timed_ok(RecordCard::Result r, uint64_t t0, const char* what);
  void timed(uint64_t t0, const char* what);
  void took(uint32_t us, const char* what);
  void failure(const char* what);
  void step_scan();
  void map_read_done(const CardCall& c, RecordCard::Result r);
  void map_done(uint32_t n, bool unread = false);
  void issue_save();
  void complete_save();
  bool hand_over(CardCall::Op op, const char* path, const char* path2, uint32_t len, const char* what);
  void step_bench(bool limp);
  void step_delete();
  bool want_save(uint64_t now) const;
  bool data_waiting() const;
  uint32_t unsaved_bytes() const;
  void watch_behind(const Moment& m, uint64_t now);
  void say(kilo_rec_card_t c, const char* what);
  void saved_ok(uint64_t now);
  void begin_save();
  void next_save_part();
  void add_file(uint32_t boot, uint32_t seq, uint32_t size);
  void drop_file(uint32_t i);
  void count_unfetched();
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
  CardHand& hand_;
  MetricsSource* metrics_ = nullptr;
  MapStore* map_ = nullptr;
  uint32_t map_off_ = 0, map_n_ = 0, map_saves_ = 0;  // of the map being written, or read at the start
  bool map_part() const;
  enum class New : uint8_t { NotAsked, ToName, Named };  // the scan, with no map there: whether a new one is that was not yet given its name
  New map_new_ = New::NotAsked;
  bool map_unread_ = false;    // a read of the map's file failed: it is there, and not read whole
  bool map_due_ = false;       // the scan is over and the map's file not read yet: it waits for the first save
  uint64_t map_due_us_ = 0;    // ... since when
  uint32_t saves_ = 0;         // saves that came to their end

  Phase phase_ = Phase::NoCard;
  Job job_ = Job::None;
  bool save_now_ = false;
  uint32_t boot_ = 0;
  uint64_t last_save_us_ = 0;
  uint64_t last_run_saved_us_ = 0;
  uint64_t last_metrics_us_ = 0;
  uint64_t backoff_until_ = 0;
  uint64_t no_card_us_ = 0;                 // the card was first asked for and was not there, or did not read; 0: it was
  uint64_t backoff_us_ = 0;
  uint32_t failures_ = 0;                   // in a row
  uint32_t writes_ = 0, write_max_us_ = 0, slow_ = 0, errors_ = 0;
  uint32_t loop_calls_ = 0, loop_max_us_ = 0, core_calls_ = 0;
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
  bool cap_set_ = false;
  uint32_t known_boot_ = 0;                 // the boots up to here are in the repository (bN.known)
  uint32_t unfetched_pct_ = 0;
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
  bool cap_done_ = false;                   // this save's cap can do no more (only this boot's files are left)
  // the call with the card's core
  bool handed_ = false;
  Job pend_job_ = Job::None;                // the job it is for
  const char* pend_what_ = "";
  bool pend_fresh_ = false;                 // BlocksOpen: a new file ...
  uint32_t pend_seq_ = 0;                   // ... whose first seq
  uint32_t pend_used_ = 0, pend_n_ = 0;     // BlocksWrite: the block's length, the bytes in this write
  uint32_t pend_runs_ = 0;                  // RunsCreate: rec_.runs_changed() it saves
  bool pend_last_ = false;                  // RunsWrite: the index's last chunk
  uint32_t pend_file_ = 0;                  // Cap: the file's index in files_
  uint32_t delete_boot_ = 0;
  bool delete_on_ = false;                  // a delete waits: the loop's calls, between saves, in quiet passes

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
    uint32_t off;           // the next header's offset in it (a log: the next byte's)
    bool pend;              // a block waits for the next header's t0 to decide
    uint32_t pend_seq, pend_file_seq, pend_off, pend_used;
    uint64_t pend_t0;
    bool streaming;         // sending the chosen block
    uint32_t s_file_seq, s_off, s_used, s_pos, s_seq;
    bool opened;            // the card file of s_/off is open
    uint32_t open_seq;
    uint32_t last_seq;
    bool done_files;
    bool lost;              // the file it was at was removed (the cap)
  } rd_ = {};
  bool rd_next_file();
  int32_t rd_step(uint8_t* out, uint32_t n);
  bool rd_open(uint32_t file_seq);
};

}  // namespace record
}  // namespace kilo

#endif
