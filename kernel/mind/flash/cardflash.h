// cardflash: the body firmware from the SD card, once, at boot (the card
// route, `kilo card PATH`). The laptop puts body.bin and body.json next to
// kernel7.img; at the next boot the mind compares the manifest with what
// the body reports in its HELLO, flashes it with the same Flasher the
// laptop's FLASH_* use, and writes what happened to body-result.txt on the
// card, so a laptop that reads the card later (`kilo card PATH --status`)
// can tell without a network.
//
// When: once per boot, after the body's first HELLO and its first TELEMETRY
// (the battery), or kHelloWaitUs after the link came up with no HELLO
// (no firmware, a broken one, or the body is off), and only while the card
// is free (poll(card_free): no kernel update writing it, no laptop
// flash holding the UART).
//
// The rules, in this order (decide_card_flash(), each logged):
//   1. no body.json: nothing (no image on the card is not an error), but
//      REFUSED when the body speaks another protocol than this mind: it is
//      not driven (link/body_state.h proto_ok) and nothing here mends that
//   2. body.json or body.bin fails its checks (not a manifest, no body.bin,
//      size or CRC-32 not the manifest's: a half-copied file): REFUSED,
//      checked again at every boot (copying it whole again is the cure)
//   3. the body's HELLO reports the manifest's build: SAME, no flash; REFUSED
//      when that build speaks another protocol than this mind
//   4. body-result.txt says a flash of this very image (build, size and
//      CRC-32) FAILED: not retried. Only a changed image (or `kilo card`,
//      which removes body-result.txt when it writes the image) tries again.
//      This is what keeps a bad image from flashing at every boot. A
//      fresh card (or any card kilo card writes) has no body-result.txt, so
//      it tries a bad image once: one failed flash, recorded, then never
//      again while the image stays.
//   5. the pack at rest (Kilo's battery, power/battery.h Battery) under its
//      flash mark (spec [battery] flash_min_mv): REFUSED, checked again at
//      the next boot (charge it first). The check runs right after the first
//      TELEMETRY, so the pack at rest is the highest reading so far: he has
//      not moved yet, so that is the pack at rest. On USB power, or with no
//      TELEMETRY (no firmware), there is no reading and no refusal.
//   6. otherwise FLASH: then FLASHED (the HELLO after the reset reports the
//      image's build) or FAILED (the flasher's error; recorded once the
//      body's HELLO comes again, or kHelloWaitUs after the flasher ended).
// A flash attempt is never repeated within a boot, and nothing here reboots
// anything, so there is no loop.
//
// What is written (body-result.txt, via body-result.new and a rename): for
// FLASHED, FAILED and REFUSED, and for SAME unless the file already says
// FLASHED or SAME for this image (so a good flash's record, with its log,
// stays until the next image). record() writes it: a line a key,
// `error` (enum flash_error) the reason the laptop says what to do from, then the log.
//
// The signals (CardFlashHost::card_signal, signal/signal.h):
// before a flash Flashing (the eyes steady white), then kAnnounceUs for the
// Mind to send it before the flasher takes the line (the body cannot drive
// its lights while it is reprogrammed: they keep that white); after it
// nothing when it worked (the white lasts until the Mind's ready, which
// waits for this check: Mind::hold_ready) or Failed (three red, the hiss);
// Refused (three purple, the hiss) for a refusal. Nothing else while the
// flash runs: the main loop pauses everything on the link meanwhile, the
// sound player too.
#ifndef KILO_MIND_FLASH_CARDFLASH_H
#define KILO_MIND_FLASH_CARDFLASH_H
#include <stdint.h>
#include "flash/flasher.h"
#include "flash/image.h"
#include "link/serial_link.h"
#include "power/battery.h"
#include "platform.h"
#include "signal/signal.h"
#include "util/logring.h"

namespace kilo {

// The result file, next to body.json on the card's FAT partition.
constexpr const char* kResultFile = "body-result.txt";
constexpr const char* kResultNewFile = "body-result.new";
// Its first line: the format.
constexpr const char* kResultMagic = "kilo-body-result 1";

enum class CardOutcome : uint8_t { None, Flashed, Failed, Refused, Same };
// "flashed", "failed", "refused", "same", "none".
const char* card_outcome_name(CardOutcome o);

// What body-result.txt says (the lines the mind reads back).
struct CardRecord {
  CardOutcome outcome;
  Manifest image;  // the card's image it is about (zeros when body.json was unreadable)
};
// The "outcome:" and "image:" lines of a result file; false if text is not one.
bool parse_card_record(const char* text, uint32_t len, CardRecord& out);

// What the decision looks at.
struct CardFacts {
  bool has_manifest;         // body.json is on the card
  uint8_t image_error;       // enum flash_error: why body.json/body.bin fail their checks; NONE: the image is good
  Manifest manifest;         // body.json's (when it parsed)
  bool has_hello;            // the body's HELLO
  uint32_t body_build;       // ... its fw_build
  bool other_protocol;       // ... it speaks another protocol than this mind, which does not drive it
  bool has_battery;          // a pack at rest (a TELEMETRY with a reading, not on USB power)
  uint16_t rested_mv;        // ... in mV
  uint16_t flash_min_mv;     // the flash mark (power/battery.h BatteryMarks)
  bool has_record;           // body-result.txt parsed
  CardRecord record;
};

enum class CardAction : uint8_t { Nothing, Refuse, Same, NotRetried, Flash };

// The rules above. Refuse, NotRetried: *error says why (enum flash_error), else it is NONE.
CardAction decide_card_flash(const CardFacts& f, uint8_t* error);

// Who hears of the outcome: the signals (the eyes and the sounds), and a walk to stop before the flash.
class CardFlashHost {
 public:
  virtual void card_signal(signals::Signal s, const char* why) = 0;
  // Right before the flasher takes the UART (a walk the remote started in the first seconds ends first).
  virtual void card_before_flash() {}
  // What became of the card's image, for the flight recorder (FLASH).
  virtual void card_flash_over(const kilo_rec_flash_t& /*f*/, const char* /*why*/) {}
  // body-result.txt could not be written: the card does not say what became of it.
  virtual void card_result_lost() {}

 protected:
  ~CardFlashHost() = default;
};

class CardFlash {
 public:
  static constexpr uint64_t kHelloWaitUs = 3000000;     // no HELLO this long after begin(): decide without one
  static constexpr uint64_t kTelemetryWaitUs = 1000000; // after the HELLO, wait this long for a TELEMETRY
  static constexpr uint32_t kLogLines = 48;             // log lines kept in the result file, at most
  static constexpr uint32_t kResultMax = 9216;
  static constexpr uint32_t kManifestMax = 1024;
  static constexpr uint32_t kRecordReadMax = 1024;      // the result file's head: its key lines
  static constexpr uint64_t kAnnounceUs = 150000;       // Flashing signalled this long before the flasher starts

  // card: the FAT partition (the kernel updater's store: the same files
  // next to kernel7.img). image: a 32 KB image of its own (not the laptop's).
  // battery: Kilo's (Mind::kilo().now.battery), which the Mind keeps from the link's TELEMETRY.
  CardFlash(KernelStore& card, FlashImage& image, Flasher& flasher, SerialLink& link, const power::Battery& battery,
            Clock& clock, Log& log);
  // The log lines from the check to the end go into the result file.
  void set_ring(const LogRing* ring) { ring_ = ring; }
  void set_host(CardFlashHost* host) { host_ = host; }
  void set_mind_build(uint32_t build) { mind_build_ = build; }

  // The link has come up (link.connect()): the wait for the HELLO starts.
  void begin();
  // Every pass of the main loop after the Mind's poll(). card_free: the
  // card and the UART are nobody else's (see above). The card is read in
  // one pass (body.json, body.bin, body-result.txt: tens of ms) and written
  // in one (the result).
  void poll(bool card_free);

  bool done() const { return step_ == Step::Done; }
  // The flasher runs the card's image (so its end is this one's to report).
  bool flashing() const { return step_ == Step::Flashing; }
  CardOutcome outcome() const { return outcome_; }
  CardAction action() const { return action_; }
  // The result file as last written (or formatted), for the tests.
  const char* result_text() const { return text_; }

 private:
  enum class Step : uint8_t { Idle, Waiting, Announce, Flashing, Done };

  void decide();
  void load(CardFacts& f);
  int32_t read_file(const char* name, char* buf, uint32_t cap);  // bytes, -1 missing, -2 too big, -3 failed
  uint8_t load_image(const Manifest& m);  // enum flash_error; not NONE: why_ says it
  void start_flash();
  void finish_flash();
  void record(CardOutcome outcome, uint8_t error, const char* why);                // the result file
  void over(CardOutcome outcome, uint8_t error, const char* why);  // told once a boot, whatever was decided
  bool write_result();
  bool other_protocol() const { return link_.state().has_hello && link_.state().proto_ok == 0; }
  void tell(signals::Signal s, const char* why);
  uint32_t ms_since_begin() const { return (uint32_t)((clock_.now_us() - begin_us_) / 1000u); }

  KernelStore& card_;
  FlashImage& image_;
  Flasher& flasher_;
  SerialLink& link_;
  const power::Battery& battery_;
  Clock& clock_;
  Log& log_;
  const LogRing* ring_ = nullptr;
  CardFlashHost* host_ = nullptr;
  uint32_t mind_build_ = 0;

  Step step_ = Step::Idle;
  CardAction action_ = CardAction::Nothing;
  CardOutcome outcome_ = CardOutcome::None;
  uint64_t begin_us_ = 0;
  uint64_t hello_seen_us_ = 0;  // this check first saw a HELLO (the link asks again while no TELEMETRY comes)
  uint64_t flash_us_ = 0;       // the flasher started (Announce: was signalled)
  uint64_t ended_us_ = 0;       // the flasher was first seen done (a failure waits for a HELLO from then)
  uint32_t first_seq_ = 0;  // the log ring's first line of this check
  CardFacts facts_ = {};
  char why_[160] = {};
  char text_[kResultMax] = {};
};

}  // namespace kilo

#endif
