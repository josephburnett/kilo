#include "record/reader.h"
#include <stdlib.h>
#include <algorithm>
#include "flash/crc32.h"
#include "record/old_text.h"

namespace kilo {
namespace recording {
namespace {

constexpr uint32_t kHeader = sizeof(kilo_record_block_header_t);
constexpr char kKrec[] = "KILOREC\n", kKwalk[] = "KILOWALK\n";

uint32_t u32(const uint8_t* p) {
  uint32_t v;
  memcpy(&v, p, 4);
  return v;
}

// The next block's magic at or after i (n: none).
uint32_t next_magic(const uint8_t* p, uint32_t n, uint32_t i) {
  constexpr uint32_t magic = KILO_HOST_RECORD_BLOCK_MAGIC;
  while (i + 4 <= n) {
    const void* hit = memchr(p + i, (int)(magic & 0xFF), n - i - 3);
    if (hit == nullptr) return n;
    i = (uint32_t)((const uint8_t*)hit - p);
    if (u32(p + i) == magic) return i;
    i++;
  }
  return n;
}

bool is_frame(uint8_t kind) { return kind == KILO_WALK_RECORD_RX || kind == KILO_WALK_RECORD_TX; }
bool is_text(uint8_t kind) { return kind == KILO_WALK_RECORD_LOG || kind == KILO_WALK_RECORD_MARK; }

}  // namespace

std::string_view kind_of_file(const uint8_t* data, size_t n) {
  if (n >= sizeof kKrec - 1 && memcmp(data, kKrec, sizeof kKrec - 1) == 0) return ".krec";
  if (n >= sizeof kKwalk - 1 && memcmp(data, kKwalk, sizeof kKwalk - 1) == 0) return ".kwalk";
  return {};
}

std::vector<uint8_t> as_file(std::string_view meta, const uint8_t* data, size_t n) {
  if (meta.size() > UINT16_MAX) return {};
  std::vector<uint8_t> out(kKrec, kKrec + sizeof kKrec - 1);
  out.push_back((uint8_t)meta.size()), out.push_back((uint8_t)(meta.size() >> 8));
  out.insert(out.end(), meta.begin(), meta.end());
  out.insert(out.end(), data, data + n);
  return out;
}

bool is_old_frame(uint8_t msg, uint32_t len) {
  struct Table {
    uint16_t len[256] = {};  // + 1; 0: no frame of the past
    bool today[256] = {};
    constexpr Table() {
      for (const LayoutRow& l : kLayouts) {
        if (l.kind != KILO_WALK_RECORD_RX && l.kind != KILO_WALK_RECORD_TX) continue;
        if (l.old) len[l.msg] = (uint16_t)(l.size + 1);
        else today[l.msg] = true;
      }
    }
  };
  static constexpr Table kTypes;
  return kTypes.len[msg] != 0 && (!kTypes.today[msg] || len + 1 == kTypes.len[msg]);
}

bool next_raw(const uint8_t* body, uint32_t n, uint32_t i, Raw* out) {
  kilo_walk_record_header_t h;
  if (i + sizeof h > n) return false;
  memcpy(&h, body + i, sizeof h);
  *out = {i, i + (uint32_t)sizeof h, h.len, 0, h.t_us, h.kind};
  if (h.kind >= KILO_HOST_RECORD_LONG_KIND) {
    kilo_walk_record_long_header_t l;
    if (i + sizeof l > n) return false;
    memcpy(&l, body + i, sizeof l);
    out->len = l.len_lo | (uint32_t)l.len_hi << 8;
    out->at = i + (uint32_t)sizeof l;
  }
  out->have = std::min(out->len, n - out->at);
  return true;
}

bool Recording::open(const uint8_t* data, size_t n) {
  *this = Recording();
  bytes_.assign(data, data + n);
  data_at_ = 0;
  const std::string_view kind = kind_of_file(data, n);
  const bool contained = !kind.empty(), walk = kind == ".kwalk";
  if (contained) {
    const size_t m = kind == ".krec" ? sizeof kKrec - 1 : sizeof kKwalk - 1;
    const size_t len = n < m + 2 ? n : data[m] | (size_t)data[m + 1] << 8;
    if (m + 2 + len > n) {
      why_ = "cut off within its meta";
      return false;
    }
    meta_.assign((const char*)data + m + 2, len);
    data_at_ = m + 2 + len;
  }
  data_end_ = n;
  const bool in_blocks = n - data_at_ >= 4 && u32(data + data_at_) == KILO_HOST_RECORD_BLOCK_MAGIC;
  const uint32_t first = (uint32_t)std::min(n, (size_t)KILO_HOST_RECORD_BLOCK_BYTES);
  if (!contained && !in_blocks && n != 0 && next_magic(data, first, 0) == first) {  // (a damaged first block: the next is there)
    why_ = "not a recording (.krec, .kwalk or its blocks)";
    return false;
  }
  if (walk && !in_blocks) {
    bare_ = true;
    read_body((uint32_t)data_at_, (uint32_t)(n - data_at_), 0);
  } else {
    read_blocks();
  }
  unflag_keys();
  settle();
  if (!facts()) {
    make_typed_records(this);
    settle();
  }
  return true;
}

void Recording::open_log(const char* text, size_t n) {
  *this = Recording();
  // each line kept as a LOG record's payload: the level's byte before the text
  for (size_t i = 0; i < n;) {
    const char* end = (const char*)memchr(text + i, '\n', n - i);
    const size_t stop = end != nullptr ? (size_t)(end - text) : n;
    const std::string line(text + i, stop - i);
    i = stop + 1;
    char* p;
    const double t = strtod(line.c_str(), &p);
    const char* first = line.c_str() + strspn(line.c_str(), " \t");
    if (*first < '0' || *first > '9' || p[0] != ' ' || p[1] < 'A' || p[1] > 'Z' || p[2] != ' ') continue;
    const bool seconds = memchr(first, '.', (size_t)(p - first)) != nullptr;
    const char* levels = "DIWE";
    const char* l = strchr(levels, p[1]);
    std::string body(1, l != nullptr ? (char)(l - levels) : (char)0xFF);  // (M: the session's lines)
    body += p + 3;
    while (body.back() == '\r') body.pop_back();
    Item it{(int64_t)(t * (seconds ? 1e6 : 1e3) + 0.5), (uint32_t)bytes_.size(), (uint32_t)body.size(),
            KILO_WALK_RECORD_LOG, 0, 0, 0, (uint32_t)bytes_.size()};
    bytes_.insert(bytes_.end(), body.begin(), body.end());
    items_.push_back(it);
  }
  settle();
  make_typed_records(this);
  settle();
}

void Recording::read_blocks() {
  const uint8_t* p = bytes_.data() + data_at_;
  const uint32_t n = (uint32_t)(data_end_ - data_at_);
  uint32_t i = 0;
  while (i + kHeader <= n) {
    if (u32(p + i) != KILO_HOST_RECORD_BLOCK_MAGIC) {
      const uint32_t j = next_magic(p, n, i + 1);
      garbage_ += j - i;
      i = j;
      continue;
    }
    kilo_record_block_header_t h;
    memcpy(&h, p + i, sizeof h);
    if (h.seq == kNotABlock) {
      garbage_ += h.records;
      i += std::max(h.used, kHeader);
      continue;
    }
    Block b{h.seq, h.boot, (int64_t)((uint64_t)h.t0_us_hi << 32 | h.t0_us_lo), h.used, h.records, h.skipped, h.crc32, i,
            std::min(h.used, n - i), Problem::None};
    if (h.used < kHeader || h.used > KILO_HOST_RECORD_BLOCK_BYTES) {
      b.problem = Problem::Size;
      blocks_.push_back(b);
      const uint32_t j = next_magic(p, n, i + 4);
      garbage_ += j - i - kHeader;
      i = j;
      continue;
    }
    const uint32_t body = b.have - kHeader;
    if (b.have < h.used) {
      b.problem = Problem::Cut;
    } else if (h.crc32 != 0 && crc32(p + i + kHeader, body) != h.crc32) {
      b.problem = Problem::Crc;
    }
    blocks_.push_back(b);
    if (b.read()) read_body((uint32_t)data_at_ + i + kHeader, body, b.t0_us);
    i += b.have;
  }
  if (i < n) garbage_ += n - i;
}

void Recording::read_body(uint32_t start, uint32_t n, int64_t t0) {
  const uint8_t* body = bytes_.data() + start;
  Raw r;
  for (uint32_t i = 0; next_raw(body, n, i, &r); i = r.at + r.len) {
    if (r.have < r.len) {  // cut off: the block was still being written
      bad_records_++;
      return;
    }
    Item it{t0 + r.t_us, start + r.at, r.len, r.kind, 0, 0, 0, start + r.at};
    if (is_frame(r.kind)) {
      if (r.len < 2) {
        bad_records_++;
        continue;
      }
      it.msg = body[r.at];
      it.seq = body[r.at + 1];
      it.at += 2;
      it.len -= 2;
      if (is_old_frame(it.msg, it.len)) it.flags |= Item::kOld;
    } else if (r.kind == KILO_WALK_RECORD_LOG ? r.len < 1 : !is_text(r.kind) && layout_of(r.kind) == nullptr) {
      bad_records_++;
      continue;
    } else if (r.kind == KILO_WALK_RECORD_REDUCED || r.kind == KILO_WALK_RECORD_RAW) {
      if (r.len < sizeof(kilo_rec_picture_t) || (as<kilo_rec_picture_t>(it).flags & KILO_PICTURE_FLAGS_BLOCK)) {
        bad_records_++;  // (BLOCK: a stretch nothing could be read in)
        continue;
      }
    } else if (r.kind >= KILO_WALK_RECORD_PLAY_BEGIN) {
      typed_ = true;
      if (r.kind == KILO_WALK_RECORD_START) {
        const auto s = as<kilo_rec_start_t>(it);
        format_ = s.walk_format, body_ = s.body;
      }
    }
    items_.push_back(it);
  }
}

uint16_t Recording::body() const {
  static constexpr uint16_t kBodies[][2] = KILO_BODIES_INIT;  // {id, first boot (0: not known)}
  uint16_t body = body_;
  for (const Block& b : blocks_)
    for (const auto& k : kBodies)
      if (b.read() && k[1] != 0 && b.boot >= k[1] && k[0] > body) body = k[0];
  return body;
}

void Recording::make(int64_t t_us, uint8_t kind, const void* rec, uint32_t size,
                     std::initializer_list<std::string_view> texts, uint8_t msg) {
  Item it{t_us, (uint32_t)bytes_.size(), 0, kind, msg, 0, Item::kMade, (uint32_t)bytes_.size()};
  const uint8_t* r = (const uint8_t*)rec;
  bytes_.insert(bytes_.end(), r, r + size);
  bool first = true;
  for (std::string_view t : texts) {
    if (!first) bytes_.push_back(0);
    first = false;
    bytes_.insert(bytes_.end(), t.begin(), t.end());
  }
  it.len = (uint32_t)bytes_.size() - it.at;
  items_.push_back(it);
}

// POSE had a flag for the balance until protocol 3.4; the support each key declares says it since, and the board refuses
// a key with it. Here once, for all who play or compare a recorded key: read without it, the file's own bytes left alone.
void Recording::unflag_keys() {
  constexpr uint8_t kBalance = 0x10;
  constexpr uint32_t kFrame = 2, kFlags = offsetof(kilo_pose_t, flags);  // (a frame's type and number lie before its payload)
  for (Item& i : items_) {
    if (i.kind != KILO_WALK_RECORD_TX || i.msg != KILO_MSG_POSE || (i.flags & Item::kOld) || i.len <= kFlags) continue;
    if (!(bytes_[i.at + kFlags] & kBalance)) continue;
    const uint32_t from = i.at - kFrame, to = (uint32_t)bytes_.size();
    bytes_.resize(to + kFrame + i.len);
    memcpy(&bytes_[to], &bytes_[from], kFrame + i.len);
    i.at = to + kFrame;
    bytes_[i.at + kFlags] &= (uint8_t)~kBalance;
  }
}

void Recording::settle() {
  auto before = [](const Item& a, const Item& b) { return a.t_us < b.t_us; };
  if (!std::is_sorted(items_.begin(), items_.end(), before)) std::stable_sort(items_.begin(), items_.end(), before);
}

std::string_view Recording::text(const Item& i, int k) const {
  const LayoutRow* l = layout_of(i.kind);
  std::string_view s = l != nullptr ? chars(i, l->size) : std::string_view();
  for (; k > 0; k--) {
    const size_t end = s.find('\0');
    if (end == std::string_view::npos) return {};
    s.remove_prefix(end + 1);
  }
  return s.substr(0, s.find('\0'));
}

std::vector<Recording::Gap> Recording::gaps() const {
  std::vector<const Block*> have;
  for (const Block& b : blocks_)
    if (b.read()) have.push_back(&b);
  std::stable_sort(have.begin(), have.end(),
                   [](const Block* a, const Block* b) { return a->boot != b->boot ? a->boot < b->boot : a->seq < b->seq; });
  std::vector<Gap> out;
  const Block* before = nullptr;
  for (const Block* b : have) {
    if (before != nullptr && before->boot != b->boot) before = nullptr;
    const uint32_t next = before != nullptr ? before->seq + 1 : 0;
    if (b->seq > next) out.push_back({b->boot, next, b->seq - next, before != nullptr ? before->t0_us : INT64_MIN, b->t0_us});
    before = b;
  }
  if (before != nullptr) {  // damaged ones after the last that reads
    uint32_t n = 0;
    for (const Block& b : blocks_) n += !b.read() && b.offset > before->offset;
    if (n > 0) out.push_back({before->boot, before->seq + 1, n, before->t0_us, INT64_MIN});
  }
  return out;
}

int64_t Recording::first_us() const {
  int64_t t = -1;
  for (const Block& b : blocks_)
    if (b.read() && (t < 0 || b.t0_us < t)) t = b.t0_us;
  return t >= 0 ? t : items_.empty() ? 0 : items_.front().t_us;
}

int64_t Recording::last_us() const { return items_.empty() ? 0 : items_.back().t_us; }

const LayoutRow* layout_of(uint8_t kind, uint8_t msg, bool old) {
  for (const LayoutRow& l : kLayouts)
    if (l.kind == kind && l.msg == msg && !!l.old == old) return &l;
  return nullptr;
}

bool find_column(std::string_view name, Column* out) {
  const size_t dot = name.find('.');
  const std::string_view row = name.substr(0, dot);
  std::string_view field = dot == std::string_view::npos ? std::string_view() : name.substr(dot + 1);
  out->index = 0;
  const size_t bracket = field.find('[');
  if (bracket != std::string_view::npos) {
    out->index = (uint32_t)atoi(std::string(field.substr(bracket + 1)).c_str());
    field = field.substr(0, bracket);
  }
  for (const StreamRow& s : kStreams) {
    if (row != s.name) continue;
    if (field.empty()) field = s.field;
    out->layout = layout_of(s.kind, s.msg);
    if (out->layout == nullptr) return false;
    for (int i = 0; i < out->layout->n; i++) {
      out->field = &out->layout->fields[i];
      if (field == out->field->name) return out->index < out->field->count;
    }
    return false;
  }
  return false;
}

double value_of(const Recording& r, const Item& i, const Column& c) {
  const uint32_t size = c.field->type == 'b' || c.field->type == 'B' ? 1 : c.field->type == 'I' || c.field->type == 'i' ? 4 : 2;
  const uint32_t at = c.field->at + c.index * size;
  uint8_t raw[4] = {};
  if (at + size <= i.len) memcpy(raw, r.payload(i) + at, size);
  const uint32_t v = u32(raw);
  const double x = c.field->type == 'b' ? (double)(int8_t)v : c.field->type == 'h' ? (double)(int16_t)v
                   : c.field->type == 'i' ? (double)(int32_t)v : (double)v;
  return x * c.field->factor;
}

std::string_view MarkLine::get(std::string_view key) const {
  for (const Pair& p : fields)
    if (p.key == key) return p.value;
  return {};
}

bool MarkLine::has(std::string_view key) const {
  for (const Pair& p : fields)
    if (p.key == key) return true;
  return false;
}

MarkLine parse_mark(std::string_view text) {
  constexpr size_t kNone = std::string_view::npos;
  MarkLine m;
  const size_t sp = text.find(' ');
  m.word = text.substr(0, sp);
  std::string_view rest = sp == kNone ? std::string_view() : text.substr(sp + 1);
  if (m.word == "key") {
    m.fields.push_back({"text", rest});
    return m;
  }
  while (true) {
    const size_t start = rest.find_first_not_of(' ');
    if (start == kNone) return m;
    rest.remove_prefix(start);
    const size_t eq = rest.find('=');
    if (eq == kNone || rest.substr(0, eq).find(' ') != kNone) return m;
    const std::string_view key = rest.substr(0, eq), tail = rest.substr(eq + 1);
    const size_t end = tail.find(' ');
    std::string_view value = tail.substr(0, end);
    rest = end == kNone ? std::string_view() : tail.substr(end + 1);
    bool all = key == "why" || key == "text";
    if (key == "reason" && !all) {
      const size_t more = rest.find_first_not_of(' ');
      if (more != kNone) {
        const std::string_view next = rest.substr(more);
        all = next.substr(0, next.find(' ')).find('=') == kNone;
      }
    }
    if (all) {
      value = tail;
      rest = {};
    }
    bool had = false;
    for (Pair& p : m.fields)
      if (p.key == key) p.value = value, had = true;
    if (!had) m.fields.push_back({key, value});
  }
}

}  // namespace recording
}  // namespace kilo
