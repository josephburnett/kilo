// keeper: see keeper.h.
#include "flash/keeper.h"
#include "util/fmt.h"
#include "util/log.h"

namespace kilo {

BodyKeeper::BodyKeeper(KernelStore& card, Flasher& flasher, Log& log) : card_(card), flasher_(flasher), log_(log) {}

bool BodyKeeper::write_file(const char* name, const uint8_t* data, uint32_t len) {
  if (card_.create(name) != KernelStore::Result::Ok) {
    logf(log_, LogLevel::Warn, "--persist: cannot create %s", name);
    return false;
  }
  bool ok = card_.write(data, len) == KernelStore::Result::Ok;
  bool closed = card_.close() == KernelStore::Result::Ok;  // the data are on the card
  if (!ok || !closed) {
    logf(log_, LogLevel::Warn, "--persist: writing %s failed", name);
    card_.remove(name);
    return false;
  }
  return true;
}

bool BodyKeeper::removed(const char* name) {
  KernelStore::Result r = card_.remove(name);
  if (r == KernelStore::Result::Failed) {
    logf(log_, LogLevel::Warn, "--persist: cannot remove %s", name);
    return false;
  }
  return true;
}

bool BodyKeeper::persist(const FlashImage& img) {
  if (!img.ready()) return false;
  const Manifest& m = img.manifest();
  char text[128];
  uint32_t n = format_manifest(m, text, sizeof text);
  if (n == 0 || !removed(kManifestFile) || !write_file(kImageFile, img.page(0), m.size) ||
      !write_file(kManifestFile, (const uint8_t*)text, n)) {
    logf(log_, LogLevel::Warn, "--persist: the image is NOT on the SD card as %s; the body runs it anyway", kImageFile);
    return false;
  }
  logf(log_, LogLevel::Info, "--persist: wrote %s (%u bytes) and %s for build %08x: the boot flash check keeps it",
       kImageFile, (unsigned)m.size, kManifestFile, (unsigned)m.build);
  return true;
}

void BodyKeeper::poll(bool card_free) {
  bool busy = flasher_.busy();
  if (was_busy_ && !busy && flasher_.status().phase == KILO_FLASH_PHASE_DONE && flasher_.persist()) {
    const FlashImage* img = flasher_.image();
    if (img != nullptr && img->ready() &&
        image_.load_from(img->manifest(), img->page(0), img->manifest().size) == KILO_FLASH_ERROR_NONE)
      pending_ = true;
  }
  was_busy_ = busy;
  if (!pending_ || !card_free) return;
  pending_ = false;
  persist(image_);
  image_.clear();
}

}  // namespace kilo
