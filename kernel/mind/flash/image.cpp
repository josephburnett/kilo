#include "flash/image.h"
#include "util/fmt.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {

// ---- body.json ----------------------------------------------------------------------
//
// Just enough JSON for one flat object of strings and numbers: the manifest
// is written by our own tools (Python's json module, format_manifest()), so
// escapes, nesting and floats are refused rather than handled.

namespace {

struct Cursor {
  const char* p;
  const char* end;

  void skip_ws() {
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) p++;
  }
  bool eat(char c) {
    skip_ws();
    if (p < end && *p == c) {
      p++;
      return true;
    }
    return false;
  }
  // A string without escapes: [*s, *s + *n). False if it is not one.
  bool string(const char** s, uint32_t* n) {
    if (!eat('"')) return false;
    const char* start = p;
    while (p < end && *p != '"') {
      if (*p == '\\' || (unsigned char)*p < 0x20) return false;
      p++;
    }
    if (p >= end) return false;
    *s = start;
    *n = (uint32_t)(p - start);
    p++;
    return true;
  }
  // An unsigned decimal integer that fits 32 bits.
  bool number(uint32_t* v) {
    skip_ws();
    const char* q = parse_dec_u32(p, end, v);
    if (q == nullptr || (q < end && (*q == '.' || *q == 'e' || *q == 'E'))) return false;
    p = q;
    return true;
  }
  bool word(const char* w) {
    skip_ws();
    const char* q = skip_lit(p, end, w);
    if (q == nullptr) return false;
    p = q;
    return true;
  }
};

bool equals(const char* s, uint32_t n, const char* lit) { return skip_lit(s, s + n, lit) == s + n; }

// Exactly 8 hex digits (either case).
bool hex32(const char* s, uint32_t n, uint32_t* v) { return parse_hex32(s, s + n, v) == s + n; }

}  // namespace

uint8_t parse_manifest(const char* text, uint32_t len, Manifest& out) {
  Cursor c = {text, text + len};
  bool have_format = false, have_build = false, have_size = false, have_crc = false;
  uint32_t format = 0;
  Manifest m = {};
  if (!c.eat('{')) return KILO_FLASH_ERROR_JSON_SYNTAX;
  if (!c.eat('}')) {
    for (;;) {
      const char* key;
      uint32_t key_len;
      if (!c.string(&key, &key_len)) return KILO_FLASH_ERROR_JSON_SYNTAX;
      if (!c.eat(':')) return KILO_FLASH_ERROR_JSON_SYNTAX;
      c.skip_ws();
      const char* s;
      uint32_t n;
      uint32_t v;
      if (equals(key, key_len, "format")) {
        if (!c.number(&format)) return KILO_FLASH_ERROR_JSON_FIELD;
        have_format = true;
      } else if (equals(key, key_len, "size")) {
        if (!c.number(&m.size)) return KILO_FLASH_ERROR_JSON_FIELD;
        have_size = true;
      } else if (equals(key, key_len, "build")) {
        if (!c.string(&s, &n) || !hex32(s, n, &m.build)) return KILO_FLASH_ERROR_JSON_FIELD;
        have_build = true;
      } else if (equals(key, key_len, "crc32")) {
        if (!c.string(&s, &n) || !hex32(s, n, &m.crc32)) return KILO_FLASH_ERROR_JSON_FIELD;
        have_crc = true;
      } else if (c.p < c.end && *c.p == '"') {  // another key: skip its value
        if (!c.string(&s, &n)) return KILO_FLASH_ERROR_JSON_SYNTAX;
      } else if (!c.number(&v) && !c.word("true") && !c.word("false") && !c.word("null")) {
        return KILO_FLASH_ERROR_JSON_SYNTAX;
      }
      if (c.eat(',')) continue;
      if (c.eat('}')) break;
      return KILO_FLASH_ERROR_JSON_SYNTAX;
    }
  }
  c.skip_ws();
  if (c.p != c.end) return KILO_FLASH_ERROR_JSON_SYNTAX;
  if (!have_format || format != kManifestFormat) return KILO_FLASH_ERROR_JSON_FORMAT;
  if (!have_build || !have_size || !have_crc) return KILO_FLASH_ERROR_JSON_MISSING;
  out = m;
  return KILO_FLASH_ERROR_NONE;
}

uint32_t format_manifest(const Manifest& m, char* out, uint32_t cap) {
  char buf[96];
  size_t n = format(buf, sizeof buf, "{\"format\": %u, \"build\": \"%08x\", \"size\": %u, \"crc32\": \"%08x\"}\n",
                    (unsigned)kManifestFormat, (unsigned)m.build, (unsigned)m.size, (unsigned)m.crc32);
  if (n + 1 > cap) return 0;
  mem_copy(out, buf, n + 1);
  return (uint32_t)n;
}

// ---- the image ---------------------------------------------------------------------

void FlashImage::clear() {
  manifest_ = {};
  received_ = 0;
  crc_.reset();
  error_ = KILO_FLASH_ERROR_NONE;
  ready_ = false;
}

uint8_t FlashImage::begin(const Manifest& m) {
  clear();
  if (m.size == 0 || m.size > kMaxSize) return KILO_FLASH_ERROR_BAD_SIZE;
  if (m.build == 0) return KILO_FLASH_ERROR_BAD_BUILD;
  manifest_ = m;
  // Erased flash reads 0xFF: the last page's tail is programmed as that.
  __builtin_memset(data_, 0xFF, pages() * kPage);
  return KILO_FLASH_ERROR_NONE;
}

uint8_t FlashImage::write(uint32_t offset, const uint8_t* data, uint32_t len) {
  if (error_ != KILO_FLASH_ERROR_NONE) return error_;
  if (manifest_.size == 0 || offset != received_ || len > manifest_.size - received_) {
    error_ = KILO_FLASH_ERROR_BAD_OFFSET;
    return error_;
  }
  mem_copy(data_ + offset, data, len);
  crc_.update(data, len);
  received_ += len;
  return KILO_FLASH_ERROR_NONE;
}

uint8_t FlashImage::finish() {
  uint8_t e = error_;
  if (e == KILO_FLASH_ERROR_NONE && manifest_.size == 0) e = KILO_FLASH_ERROR_BAD_SIZE;
  if (e == KILO_FLASH_ERROR_NONE && received_ != manifest_.size) e = KILO_FLASH_ERROR_SHORT;
  if (e == KILO_FLASH_ERROR_NONE && crc_.value() != manifest_.crc32) e = KILO_FLASH_ERROR_CRC_MISMATCH;
  if (e != KILO_FLASH_ERROR_NONE) {
    clear();
    return e;
  }
  ready_ = true;
  return KILO_FLASH_ERROR_NONE;
}

uint8_t FlashImage::load_from(const Manifest& m, const uint8_t* data, uint32_t size) {
  uint8_t e = begin(m);
  if (e != KILO_FLASH_ERROR_NONE) return e;
  if (size != m.size) {
    clear();
    return size < m.size ? KILO_FLASH_ERROR_SHORT : KILO_FLASH_ERROR_BAD_SIZE;
  }
  write(0, data, size);
  return finish();
}

bool FlashImage::needs_flash(const kilo_hello_t* hello) const {
  return ready_ && (hello == nullptr || hello->fw_build != manifest_.build);
}

}  // namespace kilo
