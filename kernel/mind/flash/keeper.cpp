// keeper: see keeper.h.
#include "flash/keeper.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"

namespace kilo {

namespace {

KeptHeader header_of(const Manifest& m) { return KeptHeader{kKeptMagic, m.build, m.size, m.crc32}; }

}  // namespace

BodyKeeper::BodyKeeper(KernelStore& card, Flasher& flasher, SerialLink& link, Log& log)
    : card_(card), flasher_(flasher), link_(link), log_(log) {}

// ---- reading ------------------------------------------------------------------------------

BodyKeeper::Kept BodyKeeper::read_kept(const char* name, FlashImage* into) {
  Kept none = {};
  if (card_.open(name) != KernelStore::Result::Ok) return none;  // missing (or no card: logged by the store)
  KeptHeader h;
  int32_t n = card_.read((uint8_t*)&h, sizeof h);
  const char* bad = nullptr;
  if (n != (int32_t)sizeof h || h.magic != kKeptMagic) bad = "not a kept image";
  else if (h.build == 0 || h.size == 0 || h.size > FlashImage::kMaxSize) bad = "a bad header";
  Manifest m = {h.build, h.size, h.crc32};
  Crc32 crc;
  uint32_t got = 0;
  if (bad == nullptr && into != nullptr && into->begin(m) != KILO_FLASH_ERROR_NONE) bad = "a bad header";
  while (bad == nullptr) {
    int32_t r = card_.read(chunk_, sizeof chunk_);
    if (r < 0) bad = "a read failed";
    if (r <= 0) break;
    if (got + (uint32_t)r > m.size) {
      bad = "longer than its header says";
      break;
    }
    crc.update(chunk_, (uint32_t)r);
    if (into != nullptr) into->write(got, chunk_, (uint32_t)r);
    got += (uint32_t)r;
  }
  card_.close();
  if (bad == nullptr && got != m.size) bad = "shorter than its header says";
  if (bad == nullptr && crc.value() != m.crc32) bad = "its CRC-32 does not match";
  if (bad == nullptr && into != nullptr && into->finish() != KILO_FLASH_ERROR_NONE) bad = "its CRC-32 does not match";
  if (bad != nullptr) {
    logf(log_, LogLevel::Warn, "kept images: %s is damaged (%s): not used", name, bad);
    if (into != nullptr) into->clear();
    return none;
  }
  Kept k = {m};
  return k;
}

bool BodyKeeper::check_file(const char* name, const Manifest& m) {
  Kept k = read_kept(name, nullptr);
  return k.ok() && k.m.build == m.build && k.m.size == m.size && k.m.crc32 == m.crc32;
}

const char* BodyKeeper::load_fallback(FlashImage& img) {
  ensure();
  if (!prev_.ok()) return "no fallback image on the card";

  Kept k = read_kept(kPrevFile, &img);
  if (!k.ok() || k.m.build != prev_.m.build) {
    img.clear();
    prev_ = {};
    return "the fallback image on the card is damaged";
  }
  return nullptr;
}

// ---- writing ------------------------------------------------------------------------------

bool BodyKeeper::write_file(const char* name, const uint8_t* head, uint32_t head_len, const uint8_t* data,
                            uint32_t len) {
  if (card_.create(name) != KernelStore::Result::Ok) {
    logf(log_, LogLevel::Warn, "kept images: cannot create %s", name);
    return false;
  }
  bool ok = head_len == 0 || card_.write(head, head_len) == KernelStore::Result::Ok;
  ok = ok && card_.write(data, len) == KernelStore::Result::Ok;
  bool closed = card_.close() == KernelStore::Result::Ok;  // the data are on the card
  if (!ok || !closed) {
    logf(log_, LogLevel::Warn, "kept images: writing %s failed", name);
    card_.remove(name);
    return false;
  }
  return true;
}

bool BodyKeeper::removed(const char* name) {
  KernelStore::Result r = card_.remove(name);
  if (r == KernelStore::Result::Failed) {
    logf(log_, LogLevel::Warn, "kept images: cannot remove %s", name);
    return false;
  }
  return true;
}

bool BodyKeeper::install(const Manifest& m) {
  if (good_.ok() && good_.m.build != m.build) {
    if (!removed(kPrevFile)) return false;
    prev_ = {};
    if (card_.rename(kGoodFile, kPrevFile) != KernelStore::Result::Ok) {
      logf(log_, LogLevel::Warn, "kept images: cannot rename %s to %s", kGoodFile, kPrevFile);
      return false;
    }
    prev_ = good_;
  } else if (!removed(kGoodFile)) {  // none, a damaged one, or this same build again
    return false;
  }
  good_ = {};
  if (card_.rename(kGoodNewFile, kGoodFile) != KernelStore::Result::Ok) {
    logf(log_, LogLevel::Warn, "kept images: cannot rename %s to %s (the next boot finishes it)", kGoodNewFile,
         kGoodFile);
    return false;
  }
  good_.m = m;
  card_.sync();
  return true;
}

bool BodyKeeper::keep(const FlashImage& img) {
  if (!img.ready()) return false;
  ensure();
  const Manifest& m = img.manifest();
  if (good_.ok() && good_.m.build == m.build && good_.m.crc32 == m.crc32) return true;  // kept already
  KeptHeader h = header_of(m);
  if (!write_file(kGoodNewFile, (const uint8_t*)&h, sizeof h, img.page(0), m.size)) return false;
  if (!check_file(kGoodNewFile, m)) {
    logf(log_, LogLevel::Warn, "kept images: %s read back differs: not kept", kGoodNewFile);
    card_.remove(kGoodNewFile);
    return false;
  }
  if (!install(m)) return false;
  if (prev_.ok())
    logf(log_, LogLevel::Info, "kept images: build %08x is the good image, %08x the fallback (kilo flash --rollback)",
         (unsigned)m.build, (unsigned)prev_.m.build);
  else
    logf(log_, LogLevel::Info, "kept images: build %08x is the good image; no fallback yet", (unsigned)m.build);
  return true;
}

bool BodyKeeper::persist(const FlashImage& img) {
  if (!img.ready()) return false;
  const Manifest& m = img.manifest();
  char text[128];
  uint32_t n = format_manifest(m, text, sizeof text);
  if (n == 0 || !removed(kManifestFile) || !write_file(kImageFile, nullptr, 0, img.page(0), m.size) ||
      !write_file(kManifestFile, nullptr, 0, (const uint8_t*)text, n)) {
    logf(log_, LogLevel::Warn, "--persist: the image is NOT on the SD card as %s; the body runs it anyway", kImageFile);
    return false;
  }
  logf(log_, LogLevel::Info, "--persist: wrote %s (%u bytes) and %s for build %08x: the boot flash check keeps it",
       kImageFile, (unsigned)m.size, kManifestFile, (unsigned)m.build);
  return true;
}

// ---- boot and the end of a flash -----------------------------------------------------------

void BodyKeeper::recover() {
  read_ = true;
  good_ = read_kept(kGoodFile, nullptr);
  prev_ = read_kept(kPrevFile, nullptr);
  if (prev_.ok() && good_.ok() && prev_.m.build == good_.m.build) prev_ = {};  // not a fallback
  Kept fresh = read_kept(kGoodNewFile, nullptr);
  if (fresh.ok()) {
    logf(log_, LogLevel::Info, "kept images: %s (build %08x) was written but not installed: installing it",
         kGoodNewFile, (unsigned)fresh.m.build);
    install(fresh.m);
  } else if (card_.remove(kGoodNewFile) == KernelStore::Result::Ok) {
    logf(log_, LogLevel::Info, "kept images: removed a damaged %s", kGoodNewFile);
  }
  logf(log_, LogLevel::Info, "kept images: good %08x, fallback %08x (0: none)", (unsigned)good_.m.build,
       (unsigned)prev_.m.build);
}

void BodyKeeper::poll(bool card_free) {
  bool busy = flasher_.busy();
  if (was_busy_ && !busy && flasher_.status().phase == KILO_FLASH_PHASE_DONE) {
    const FlashImage* img = flasher_.image();
    if (img != nullptr && img->ready() &&
        image_.load_from(img->manifest(), img->page(0), img->manifest().size) == KILO_FLASH_ERROR_NONE) {
      pending_ = true;
      persist_ = flasher_.persist();
      good_image_ = link_.state().proto_ok == 1;
      if (!good_image_)
        logf(log_, LogLevel::Warn, "kept images: build %08x speaks another protocol: not kept as good",
             (unsigned)img->manifest().build);
    }
  }
  was_busy_ = busy;
  if (!pending_ || !card_free) return;
  pending_ = false;
  if (good_image_) keep(image_);
  if (persist_) persist(image_);
  image_.clear();

}

}  // namespace kilo
