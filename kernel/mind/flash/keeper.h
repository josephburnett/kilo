// keeper: a laptop's flash kept on the SD card. A flash with --persist
// (FLASH_BEGIN flags PERSIST; `kilo update --host` sends every body image so)
// leaves its image, once it is DONE, as body.bin and body.json, the card
// route's files (flash/cardflash.h), so the boot flash check keeps the body
// on it. body.json is removed first and written last, as `kilo card` does
// (kilo/cli_card.py), so a power cut never pairs a manifest with half an
// image (and the boot check tests the CRC anyway).
//
// No earlier image is kept: git has every body build, and going back is
// building that commit and flashing or writing it. What the card holds is
// what the repository wrote (`kilo card`, `kilo update`), never anything only
// the card has.
//
// The card calls block (the SD card): poll() makes them in the pass that
// sees the flash end (a few tens of ms for 32 KB), only while the card is
// free (no kernel update), and the host server refuses a new flash while
// one waits (pending()). The image is copied when the flash ends, so
// whoever owned it may reuse it at once.
#ifndef KILO_MIND_FLASH_KEEPER_H
#define KILO_MIND_FLASH_KEEPER_H
#include <stdint.h>
#include "flash/flasher.h"
#include "flash/image.h"
#include "platform.h"

namespace kilo {

class BodyKeeper {
 public:
  BodyKeeper(KernelStore& card, Flasher& flasher, Log& log);

  // Every pass, after the Mind's poll(): a flash with persist that ended
  // DONE is copied and written as body.bin and body.json, in the first pass
  // with card_free.
  void poll(bool card_free);
  // A flash's image waits to be written.
  bool pending() const { return pending_; }

  // body.bin and body.json. False if a card call failed (logged).
  bool persist(const FlashImage& img);

 private:
  bool write_file(const char* name, const uint8_t* data, uint32_t len);
  bool removed(const char* name);

  KernelStore& card_;
  Flasher& flasher_;
  Log& log_;
  bool was_busy_ = false;
  bool pending_ = false;
  FlashImage image_;  // the flash's image, copied when it ended
};

}  // namespace kilo

#endif
