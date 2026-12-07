// keeper: the body images the mind keeps on its SD card. Two jobs on the
// card's FAT partition (the KernelStore the updater and the boot flash check
// use), both after a flash:
//
// 1. The good images, for `kilo flash --rollback`. An image is good once it
//    has run on this board: a flash of it ended DONE (the body's HELLO after
//    the reset reported the image's build, flash/flasher.h) and the body
//    speaks the mind's protocol major, or the boot flash check found the body
//    already running the card's image (SAME, flash/cardflash.h). The card
//    keeps two, each whole in one file (a header: magic, build, size,
//    CRC-32, then the image's bytes):
//      body-good.img  the last good image: what the body runs, as far as the
//                     mind knows
//      body-prev.img  the good image before it, of another build: the
//                     fallback, the one --rollback flashes. It has always run
//                     on this board.
//    A good image of another build than body-good.img's is written as
//    body-good.new, closed and read back (size and CRC-32), and only then
//    body-prev.img removed, body-good.img renamed to body-prev.img and
//    body-good.new renamed to body-good.img. A power cut leaves either a
//    damaged body-good.new (removed at the next boot) or a whole one that
//    recover() installs at the next boot as keep() would have; nothing is
//    removed before the image that replaces it is whole on the card. A
//    rollback is a flash like any other: once it is DONE its image becomes
//    body-good.img and the one rolled away from body-prev.img.
// 2. --persist (FLASH_BEGIN flags PERSIST, and every rollback): the image as
//    body.bin and body.json, the card route's files (flash/cardflash.h), so
//    the boot flash check keeps the body on it. body.json is removed first
//    and written last, as `kilo flash --sd` does (kilo/tools/body_image.py),
//    so a power cut never pairs a manifest with half an image (and the boot
//    check tests the CRC anyway).
//
// The card calls block (the SD card): poll() makes them in the pass that
// sees the flash end (a few tens of ms for 32 KB), only while the card is
// free (no kernel update, no bridge), and the host server refuses a new
// flash or a rollback while one waits (pending()). The image is copied when
// the flash ends, so whoever owned it may reuse it at once.
#ifndef KILO_MIND_FLASH_KEEPER_H
#define KILO_MIND_FLASH_KEEPER_H
#include <stdint.h>
#include "flash/flasher.h"
#include "flash/image.h"
#include "link/serial_link.h"
#include "platform.h"

namespace kilo {

constexpr const char* kGoodFile = "body-good.img";
constexpr const char* kGoodNewFile = "body-good.new";
constexpr const char* kPrevFile = "body-prev.img";

// A kept image's file: this header, then size bytes.
struct KeptHeader {
  uint32_t magic;  // kKeptMagic
  uint32_t build;
  uint32_t size;
  uint32_t crc32;
};
constexpr uint32_t kKeptMagic = 0x3149424Bu;  // "KBI1" little-endian
static_assert(sizeof(KeptHeader) == 16, "the file's header");

class BodyKeeper {
 public:
  // A kept image: its manifest, or build 0 for none.
  struct Kept {
    Manifest m;
    bool ok() const { return m.build != 0; }
  };

  BodyKeeper(KernelStore& card, Flasher& flasher, SerialLink& link, Log& log);

  // Once a boot, before anything else writes the card (the boot flash
  // check's card pass calls it; the first use does if nothing did): read
  // both kept images (whole, CRC checked: a damaged one counts as none), and
  // install or remove a body-good.new a power cut left.
  void recover();
  void ensure() {
    if (!read_) recover();
  }
  // Every pass, after the Mind's poll(): a flash that ended DONE is copied
  // and then kept (keep()) and, with persist, written as body.bin and
  // body.json, in the first pass with card_free.
  void poll(bool card_free);
  // A good image waits to be written.
  bool pending() const { return pending_; }

  // img has run on this board: it becomes body-good.img, the one before it
  // (of another build) body-prev.img. False if a card call failed (logged;
  // the card keeps what it had).
  bool keep(const FlashImage& img);
  // body.bin and body.json (--persist). False if a card call failed (logged).
  bool persist(const FlashImage& img);

  // What is kept (call ensure() first: before recover() both read none).
  const Kept& good() const { return good_; }
  const Kept& fallback() const { return prev_; }
  // The fallback into img (ready() after it), its bytes read from the card
  // and their CRC checked: null, or why not.
  const char* load_fallback(FlashImage& img);

 private:
  // A kept file read whole and checked: its manifest, or build 0. into: also its bytes.
  Kept read_kept(const char* name, FlashImage* into);
  bool write_file(const char* name, const uint8_t* head, uint32_t head_len, const uint8_t* data, uint32_t len);
  bool check_file(const char* name, const Manifest& m);
  // body-good.new is whole and holds m: body-prev.img, body-good.img, body-good.new as above.
  bool install(const Manifest& m);
  bool removed(const char* name);

  KernelStore& card_;
  Flasher& flasher_;
  SerialLink& link_;
  Log& log_;
  Kept good_ = {};
  Kept prev_ = {};
  bool read_ = false;  // recover() ran
  bool was_busy_ = false;

  bool pending_ = false;
  bool persist_ = false;
  bool good_image_ = false;  // the flash's image speaks the mind's protocol: keep it as good
  FlashImage image_;  // the flash's image, copied when it ended
  uint8_t chunk_[2048];
};

}  // namespace kilo

#endif
