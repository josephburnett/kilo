#include "record/private.h"
#include <string.h>
#include <algorithm>
#include "flash/crc32.h"
#include "record/reader.h"

namespace kilo {
namespace recording {
namespace {

using Bytes = std::vector<uint8_t>;
constexpr uint32_t kHeader = sizeof(kilo_record_block_header_t), kHead = sizeof(kilo_rec_picture_t);
constexpr uint32_t kMagic = KILO_HOST_RECORD_BLOCK_MAGIC;

void add(Bytes* out, const void* p, size_t n) { out->insert(out->end(), (const uint8_t*)p, (const uint8_t*)p + n); }
template <class T>
void add(Bytes* out, const T& v) {
  add(out, &v, sizeof v);
}

void add_long(Bytes* out, uint8_t kind, uint32_t t_us, uint32_t len) {
  kilo_walk_record_long_header_t h{};
  h.kind = kind;
  h.len_lo = (uint8_t)len;
  h.len_hi = (uint8_t)(len >> 8);
  h.t_us = t_us;
  add(out, h);
}

// A picture record with its bytes' digest in their place.
void add_digest(Bytes* out, uint8_t kind, uint32_t t_us, kilo_rec_picture_t head, const uint8_t* data, uint32_t n,
                uint32_t was_len, uint32_t boot, uint8_t flags, const PrivateStore& store) {
  kilo_picture_digest_t d{};
  d.bytes = n;
  store.put(boot, data, n, d.sha256);
  head.flags |= flags;
  head.was_len = (uint16_t)was_len;
  add_long(out, kind, t_us, kHead + sizeof d);
  add(out, head);
  add(out, d);
}

Bytes all_of_it(const uint8_t* data, uint32_t n, uint32_t boot, const PrivateStore& store) {
  Bytes out;
  kilo_rec_picture_t head{};
  head.bytes = n;
  add_digest(&out, KILO_WALK_RECORD_RAW, 0, head, data, n, 0, boot, KILO_PICTURE_FLAGS_DIGEST | KILO_PICTURE_FLAGS_BLOCK, store);
  return out;
}

// The block's header with another body behind it: its length, and a CRC as right or as wrong as it was.
void add_block(Bytes* out, kilo_record_block_header_t h, const uint8_t* was, uint32_t was_n, const Bytes& body) {
  h.used = h.used - was_n + (uint32_t)body.size();
  if (h.crc32 != 0) h.crc32 ^= crc32(was, was_n) ^ crc32(body.data(), (uint32_t)body.size());  // (0: still being written)
  add(out, h);
  add(out, body.data(), body.size());
}

bool same(const Bytes& a, const uint8_t* b, uint32_t n) { return a.size() == n && memcmp(a.data(), b, n) == 0; }

// Bytes that are no block, as a block that says so.
void add_between(Bytes* out, const uint8_t* data, uint32_t n, uint32_t boot, const PrivateStore& store) {
  const Bytes body = all_of_it(data, n, boot, store);
  kilo_record_block_header_t h{};
  h.magic = kMagic;
  h.boot = boot;
  h.seq = kNotABlock;
  h.used = kHeader + (uint32_t)body.size();
  h.records = n;
  h.crc32 = crc32(body.data(), (uint32_t)body.size());
  add(out, h);
  add(out, body.data(), body.size());
}

// The room's records of one block, on their way out of it.
struct Room {
  Bytes bytes;
  kilo_rec_kept_apart_t says = {};
  void take(const uint8_t* body, const Raw& r) {
    const uint32_t n = r.at + r.have - r.head;
    add(&bytes, r.head), add(&bytes, n), add(&bytes, body + r.head, n);
    for (int k = 0; k < kKinds; k++) {
      if (says.count[k] != 0 && says.kind[k] != r.kind) continue;
      says.kind[k] = r.kind, says.count[k]++;
      return;
    }
  }
  static constexpr int kKinds = sizeof says.kind;
};
constexpr int room_kinds() {
  int n = 0;
  for (int k = 0; k < 256; k++) n += is_of_the_room((uint8_t)k);
  return n;
}
static_assert(room_kinds() <= Room::kKinds, "rec_kept_apart has a place for each kind");

Bytes split(const uint8_t* body, uint32_t n, bool damaged, bool cut, uint32_t boot, const PrivateStore& store) {
  Bytes out;
  Room room;
  uint32_t end = 0;
  bool any = false, unknown = false;
  Raw r;
  // what is private first: a block given whole must not also give its pictures one by one
  for (uint32_t i = 0; next_raw(body, n, i, &r); i = r.at + r.len) {
    end = r.at + r.have;
    kilo_rec_picture_t head;
    if (is_picture(r.kind) && r.have > kHead) {
      memcpy(&head, body + r.at, kHead);
      any = any || !(head.flags & KILO_PICTURE_FLAGS_DIGEST);
    }
    any = any || is_of_the_room(r.kind) || r.kind == KILO_WALK_RECORD_KEPT_APART;
    unknown = unknown || (r.kind != KILO_WALK_RECORD_RX && r.kind != KILO_WALK_RECORD_TX && r.kind != KILO_WALK_RECORD_LOG &&
                          r.kind != KILO_WALK_RECORD_MARK && layout_of(r.kind) == nullptr);
  }
  if ((damaged && (any || unknown || end != n)) || (cut && unknown)) return all_of_it(body, n, boot, store);
  for (uint32_t i = 0; next_raw(body, n, i, &r); i = r.at + r.len) {
    if (is_of_the_room(r.kind)) {
      room.take(body, r);
      continue;
    }
    kilo_rec_picture_t head;
    const bool picture = is_picture(r.kind) && r.have > kHead;
    if (picture) memcpy(&head, body + r.at, kHead);
    if (picture && !(head.flags & KILO_PICTURE_FLAGS_DIGEST)) {  // (a digest: this was filtered before)
      add_digest(&out, r.kind, r.t_us, head, body + r.at + kHead, r.have - kHead, r.len, boot, KILO_PICTURE_FLAGS_DIGEST, store);
    } else {
      add(&out, body + r.head, r.at + r.have - r.head);
    }
  }
  add(&out, body + end, n - end);
  if (room.bytes.empty()) return out;
  room.says.bytes = (uint32_t)room.bytes.size();
  store.put(boot, room.bytes.data(), room.says.bytes, room.says.sha256);
  Bytes first;
  add_long(&first, KILO_WALK_RECORD_KEPT_APART, 0, sizeof room.says);
  add(&first, room.says);
  add(&first, out.data(), out.size());
  return first;
}

// The room's records back where they were in the block's body: rest is the body without them.
bool put_back(const kilo_rec_kept_apart_t& says, uint32_t boot, const PrivateStore& store, const Bytes& rest, Bytes* out) {
  Bytes kept(says.bytes);
  if (!store.get(boot, says.sha256, kept.data(), says.bytes)) return false;
  size_t used = 0;
  for (size_t i = 0; i + 8 <= kept.size();) {
    uint32_t at, n;
    memcpy(&at, &kept[i], 4), memcpy(&n, &kept[i + 4], 4);
    i += 8;
    if (at < out->size() || at - out->size() > rest.size() - used || n > kept.size() - i) return false;
    const size_t before = at - out->size();
    add(out, rest.data() + used, before);
    used += before;
    add(out, &kept[i], n);
    i += n;
  }
  add(out, rest.data() + used, rest.size() - used);
  return true;
}

bool join(const uint8_t* body, uint32_t n, uint32_t boot, const PrivateStore& store, Bytes* out) {
  uint32_t end = 0;
  Raw r;
  if (next_raw(body, n, 0, &r) && r.kind == KILO_WALK_RECORD_KEPT_APART && r.have == sizeof(kilo_rec_kept_apart_t)) {
    kilo_rec_kept_apart_t says;
    memcpy(&says, body + r.at, sizeof says);
    Bytes rest;
    return join(body + r.at + r.len, n - r.at - r.len, boot, store, &rest) && put_back(says, boot, store, rest, out);
  }
  for (uint32_t i = 0; next_raw(body, n, i, &r); i = r.at + r.len) {
    end = r.at + r.have;
    kilo_rec_picture_t head;
    const bool picture = is_picture(r.kind) && r.have >= kHead + sizeof(kilo_picture_digest_t);
    if (picture) memcpy(&head, body + r.at, kHead);
    if (!picture || !(head.flags & KILO_PICTURE_FLAGS_DIGEST)) {
      add(out, body + r.head, end - r.head);
      continue;
    }
    kilo_picture_digest_t d;
    memcpy(&d, body + r.at + kHead, sizeof d);
    Bytes data(d.bytes);
    if (!store.get(boot, d.sha256, data.data(), d.bytes)) return false;
    if (head.flags & KILO_PICTURE_FLAGS_BLOCK) {
      *out = data;
      return true;
    }
    add_long(out, r.kind, r.t_us, head.was_len);
    head.flags &= (uint8_t)~KILO_PICTURE_FLAGS_DIGEST;
    head.was_len = 0;
    add(out, head);
    add(out, data.data(), data.size());
  }
  add(out, body + end, n - end);
  return true;
}

uint32_t find_block(const uint8_t* p, uint32_t n, uint32_t from) {
  for (uint32_t i = from; i + 4 <= n; i++)
    if (memcmp(p + i, &kMagic, 4) == 0) return i;
  return n;
}

}  // namespace

Bytes without_private(const uint8_t* p, uint32_t n, const PrivateStore& store) {
  Bytes out;
  uint32_t boot = 0;
  for (uint32_t i = 0; i < n;) {
    kilo_record_block_header_t h{};
    const bool block = n - i >= kHeader && memcmp(p + i, &kMagic, 4) == 0;
    if (block) memcpy(&h, p + i, sizeof h);
    if (!block || h.used < kHeader || h.used > kBlockMost) {
      const uint32_t j = find_block(p, n, i + (block ? 4 : 1));
      add_between(&out, p + i, j - i, boot, store);
      i = j;
      continue;
    }
    boot = h.boot;
    const uint32_t have = std::min(h.used, n - i) - kHeader;
    const uint8_t* body = p + i + kHeader;
    const bool cut = have < h.used - kHeader, damaged = !cut && h.crc32 != 0 && crc32(body, have) != h.crc32;
    const Bytes kept = split(body, have, damaged, cut, boot, store);
    if (same(kept, body, have)) {
      add(&out, p + i, kHeader + have);
    } else {
      add_block(&out, h, body, have, kept);
    }
    i += kHeader + have;
  }
  return out;
}

bool with_private(const uint8_t* p, uint32_t n, const PrivateStore& store, Bytes* out) {
  out->clear();
  for (uint32_t i = 0; i < n;) {
    if (n - i < kHeader) return false;
    kilo_record_block_header_t h;
    memcpy(&h, p + i, sizeof h);
    const uint32_t have = std::min(std::max(h.used, kHeader), n - i) - kHeader;
    const uint8_t* body = p + i + kHeader;
    Bytes was;
    if (!join(body, have, h.boot, store, &was)) return false;
    if (h.seq == kNotABlock) {
      add(out, was.data(), was.size());
    } else if (same(was, body, have)) {
      add(out, p + i, kHeader + have);
    } else {
      add_block(out, h, body, have, was);
    }
    i += kHeader + have;
  }
  return true;
}

}  // namespace recording
}  // namespace kilo
