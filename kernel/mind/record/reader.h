// reader: a recording read back, beside the code that writes it (record/flight.h the blocks, record/recorder.h
// the records). The one decoder there is: the laptop's library uses it (kernel/host/core/recording.cpp), and
// nothing in Python knows a record's layout. The Pi does not need it: it is not in mind/sources.mk.
//
// What the layouts are comes from the spec, once: the packed structs the writer fills (proto/kilo_protocol.h)
// are the ones read here, and the same rows as data (proto/kilo_records.h) name each stream's record and field.
//
// What it opens:
//   .krec     "KILOREC\n", the meta's length (u16), the meta (JSON, the fetching computer's), then blocks
//   .kwalk    "KILOWALK\n", the same; then blocks, or in the oldest the bare records of one walk, their times
//             from its start (host.walk_format 1)
//   blocks    back to back, as a card's file holds them
//   a saved log's text, one line "ms L text" or "s.sss L text" each (open_log): its lines as LOG records
//
// Versions. A record's or a frame's struct only ever grows at its end (protocol/wire.toml), so a shorter one is
// an older version, and what it lacks reads as 0; a longer one is a newer version, and its tail is left out. Two
// things are older than that rule:
//   frames no protocol of today has: the spec's `old_msg` structs say which and how they lie. One whose type is
//             another message's now (FEET, POSE's since) is told by its length. Item::kOld marks them.
//   recordings of host.walk_format under 13 (no block of theirs begins with START, which says the format) hold some or all of what the mind did
//             as words in LOG and MARK. record/old_text.h makes the typed records those words stand for, once, as
//             the file is opened, so that whoever reads KEY, WALK_GOAL or BOOT reads them from every recording.
//             Item::kMade marks them. A recording that says its format is never read for its words.
//
// Damage: a block whose CRC does not match is left out, one cut short is read as far as it goes, and bytes
// between blocks are counted.
#ifndef KILO_MIND_RECORD_READER_H
#define KILO_MIND_RECORD_READER_H
#include <stdint.h>
#include <string.h>
#include <initializer_list>
#include <string>
#include <string_view>
#include <vector>
#include "proto/kilo_protocol.h"
#include "proto/kilo_records.h"

namespace kilo {
namespace recording {

constexpr uint32_t kNotABlock = 0xFFFFFFFFu;  // a block's seq: bytes that were no block (record/private.h)
// The longest a block is: the mind's, and the record the repository's filter begins one with (KEPT_APART).
constexpr uint32_t kBlockMost = KILO_HOST_RECORD_BLOCK_BYTES + sizeof(kilo_walk_record_long_header_t) + sizeof(kilo_rec_kept_apart_t);

struct Item {
  static constexpr uint8_t kOld = 1, kMade = 2;
  int64_t t_us;    // the mind's clock
  uint32_t at;     // its payload: bytes() + at (a frame's: past its type and sequence number)
  uint32_t len;
  uint8_t kind;    // enum walk_record
  uint8_t msg;     // RX, TX: the frame's type
  uint8_t seq;     // ... its sequence number
  uint8_t flags;   // kOld, kMade
};

// A file's kind by its first bytes: ".krec", ".kwalk", "" neither (its blocks may still open).
std::string_view kind_of_file(const uint8_t* data, size_t n);
// A recording as the file it is kept in (.krec), which open() reads. Empty: the meta is over 64 KB.
std::vector<uint8_t> as_file(std::string_view meta, const uint8_t* data, size_t n);

// A frame of a past protocol, whose type number means something else now, or nothing (kOld).
bool is_old_frame(uint8_t msg, uint32_t len);

namespace Problem {  // what is wrong with a block
constexpr int32_t None = 0, Cut = 1, Crc = 2, Size = 3;
}

struct Block {
  uint32_t seq, boot;
  int64_t t0_us;
  uint32_t used, records, skipped, crc32;
  uint32_t offset;  // in blocks()
  uint32_t have;    // bytes of it there (fewer than used: cut)
  int32_t problem;
  bool read() const { return problem == Problem::None || problem == Problem::Cut; }
};

// A record's header, short or long (host.record_long_kind).
struct Raw {
  uint32_t head;  // where it starts
  uint32_t at;    // its payload
  uint32_t len;   // as its header says
  uint32_t have;  // of it there
  uint32_t t_us;  // from the block's start
  uint8_t kind;
};
// The record at i, false where not even a header is left.
bool next_raw(const uint8_t* body, uint32_t n, uint32_t i, Raw* out);

template <class T>
struct At {
  int64_t t_us;
  T v;
  const Item* item;
};

class Recording {
 public:
  // The bytes are copied. False: not a recording (why()).
  bool open(const uint8_t* data, size_t n);
  void open_log(const char* text, size_t n);

  const char* why() const { return why_; }
  const std::string& meta() const { return meta_; }
  const uint8_t* blocks_bytes() const { return bytes_.data() + data_at_; }
  size_t blocks_size() const { return data_end_ - data_at_; }
  const std::vector<Block>& blocks() const { return blocks_; }
  // The blocks that should be there and are not: a boot's are numbered from 0, one by one. Lost before they were
  // saved, damaged past reading, or left out when a stretch was cut from a longer recording.
  struct Gap {
    uint32_t boot, seq, n;
    int64_t from_us, to_us;  // between the blocks beside it (INT64_MIN: before the first, or after the last)
  };
  std::vector<Gap> gaps() const;
  const std::vector<Item>& items() const { return items_; }  // by time; what came first of one moment, first
  const std::vector<uint8_t>& bytes() const { return bytes_; }
  uint32_t bad_records() const { return bad_records_; }
  uint32_t garbage() const { return garbage_; }  // bytes between blocks
  bool typed() const { return typed_; }          // it holds typed records of its own
  uint32_t format() const { return format_; }    // host.walk_format, as its blocks' START says it; 0: older than START
  // Whose recording it is ([[bodies]]): the body its START says the build was for, or a later one its boot is dated to
  // (first_boot: a recording from before START, or a build that did not know of the change yet). 0: no boot in it.
  uint16_t body() const;
  uint32_t boot() const;  // his boot it is of, by its first block that reads. 0: none
  bool facts() const { return format_ >= 13; }   // everything the mind did is a record: no words are read
  bool senses() const { return format_ >= 19; }  // STILL, RANGE, EXPOSURE, CAMERA_COUNTERS: he records them himself
  // PERCEPT, OWN_MOVE, CARD, WAY_TIPS, TOO_FAST, and a reason's code for every refusal of a flash, a key and the
  // self-measurement: an older one had these in its log's words or not at all, and none of them is a count of zero.
  bool reasons() const { return format_ >= 22; }
  bool feels() const { return format_ >= 30; }   // TOUCH_EXPECTED, TOUCH_RESIDUAL, and a PERCEPT only once the board's attitude has settled
  bool cores() const { return format_ >= 37; }   // CORE_FAULT
  bool lands() const { return format_ >= 34; }   // HARD_LANDING
  // A stop leaves at once, and STOP_WAYS follows the way it takes: an older one's are of ways nobody played.
  bool leaves_at_once() const { return format_ >= 34; }
  bool checks() const { return format_ >= 21; }  // BOARD_CLOCK .. SIGHT_RESIDUAL: his sources against each other
  bool silences() const { return format_ >= 31; }  // SILENCE
  bool settles() const { return format_ >= 29; } // SETTLED
  bool expects_pack() const { return format_ >= 24; }  // PACK_STATE .. PACK_STRETCH
  bool bare() const { return bare_; }            // host.walk_format 1

  const uint8_t* payload(const Item& i) const { return bytes_.data() + i.at; }
  std::string_view chars(const Item& i, uint32_t from = 0) const {
    return i.len > from ? std::string_view((const char*)payload(i) + from, i.len - from) : std::string_view();
  }
  // A record's or frame's struct; what an older version lacks is 0.
  template <class T>
  T as(const Item& i) const {
    T v;
    memset((void*)&v, 0, sizeof v);
    memcpy((void*)&v, payload(i), i.len < sizeof v ? i.len : sizeof v);
    return v;
  }
  // The k-th string after a typed record's struct ("" when an older version lacks it).
  std::string_view text(const Item& i, int k) const;
  // Every record of a kind, or frame of a type (old: protocol 2's).
  template <class T>
  std::vector<At<T>> of(uint8_t kind, uint8_t msg = 0, bool old = false) const {
    std::vector<At<T>> out;
    for (const Item& i : items_)
      if (i.kind == kind && i.msg == msg && !!(i.flags & Item::kOld) == old) out.push_back({i.t_us, as<T>(i), &i});
    return out;
  }
  int64_t first_us() const;  // the first block's start
  int64_t last_us() const;   // the last record's time

  // A record made from words (record/old_text.h): put in order by settle().
  void make(int64_t t_us, uint8_t kind, const void* rec, uint32_t size, std::initializer_list<std::string_view> texts,
            uint8_t msg = 0);
  uint8_t* raw(size_t item) { return bytes_.data() + items_[item].at; }  // a made one's bytes

 private:
  void read_blocks();
  void read_body(uint32_t at, uint32_t n, int64_t t0);
  void settle();

  const char* why_ = "";
  std::string meta_;
  std::vector<uint8_t> bytes_;
  size_t data_at_ = 0, data_end_ = 0;
  std::vector<Block> blocks_;
  std::vector<Item> items_;
  uint32_t bad_records_ = 0, garbage_ = 0;
  bool typed_ = false, bare_ = false;
  uint32_t format_ = 0;
  uint16_t body_ = 0;  // START's
};

// ---- the layouts -------------------------------------------------------------------------------------------
const LayoutRow* layout_of(uint8_t kind, uint8_t msg = 0, bool old = false);  // null: none (LOG, MARK, an unknown)

// A named stream: a row of protocol/streams.toml that is one field ("PITCH"), or a row and one of its fields
// ("WATCH.ahead_roll", "JOINTS.angle[3]").
struct Column {
  const LayoutRow* layout = nullptr;
  const FieldRow* field = nullptr;
  uint32_t index = 0;
};
bool find_column(std::string_view name, Column* out);
// Its value in one record, in the field's unit (degrees, mm, kg cm).
double value_of(const Recording& r, const Item& i, const Column& c);

// EVENT JOINT_TRAVEL's arg (protocol/wire.toml enum event): the joint in the top four bits, then the cut in quarter
// degrees, 12 bits signed.
struct JointTravel {
  int joint;
  double cut_deg;
};
inline JointTravel joint_travel(int16_t arg) {
  return {(uint16_t)arg >> 12, ((int16_t)(uint16_t)((uint16_t)arg << 4) >> 4) / 4.0};
}

// ---- a MARK line -------------------------------------------------------------------------------------------
// "end reason=FELL elapsed_ms=900 why=the body fell over": the word, then its fields. `why` and `text` take the
// rest of the line, and so does `reason` unless a key= follows it (a walk's end puts it last, a trick's first).
// A `key` MARK is one field, `text`.
struct Pair {
  std::string_view key, value;
};
struct MarkLine {
  std::string_view word;
  std::vector<Pair> fields;
  std::string_view get(std::string_view key) const;  // empty: none
  bool has(std::string_view key) const;
};
MarkLine parse_mark(std::string_view text);

}  // namespace recording
}  // namespace kilo

#endif
