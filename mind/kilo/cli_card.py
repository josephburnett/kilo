"""`kilo card PATH`: update Kilo through its SD card in this laptop's card
reader, with no network.

    kilo card PATH [NAME=VALUE ...] [--no-build] [--kernel IMG] [--image BIN [--manifest JSON]]
                   [--no-kernel] [--no-body] [--force] [--out DIR]
    kilo card PATH --status [--lines N] [--out DIR]
    kilo card PATH --fetch [--out DIR]

PATH is the card's boot partition (FAT) as this laptop mounted it.

Writing (the default): builds the mind kernel (``make -C kernel``, NAME=VALUE
passed on, e.g. KILO_SOUND=0) and the body firmware (as ``kilo flash``
builds it: arduino-cli, the size harness, body.bin and body.json), checks
the kernel (the mind kernel's marker; this laptop's public key built in, if
it has a key), then on the card, every file through a temporary name, read back and renamed over the old one
(CardWrite), and only where the card's copy differs:

- the boot files the source owns: ``config.txt`` (kernel/boot/config.txt) and the Pi's firmware
  (kernel/circle/boot, when ``make -C kernel boot`` has downloaded it here);
- ``kernel7.img`` (through ``kernel7.new``, as ``kilo update --host`` has the mind do);
- what older tools and minds left removed (STALE): no previous kernel or body image is kept (one that
  misbehaves is replaced by building a commit that works and writing it again);
- ``body.json`` removed, ``body.bin`` written, ``body.json`` written last (so a manifest never pairs with half
  an image), and ``body-result.txt`` removed: at the next boot the mind decides afresh
  (kernel/mind/flash/cardflash.h) and writes a new one;
- the boot count, ``kilorec/bN.known``: N the highest boot the recordings folder (--out, the repository's
  data/) holds, so the card's boots go on from there;
- then everything is flushed to the card (fsync, sync).

Nothing is carried from the old card but the recordings waiting to be fetched: what it holds after a write
is the repository's, so a fresh card written so is the same Kilo.

``--status`` names every card file that differs from the source and a boot count behind data/, then reads
what the mind left: body-result.txt (what the boot-time
flash did), the last lines of the newest saved log (kilorec/bNNNNNN.log,
when the flight recorder saves to the card), the recordings. ``--fetch``
copies every boot the recordings folder (the repository's data/) does not
hold yet into it (kilo.recordings: rec-card-bN.krec per boot, kilo-card-bN.log,
run-bN-<s>s-<kind>-<id>.krec per run, the card's
body-result.txt and body.json as card-bN-...) and refreshes its index.json,
then, into data/, everything derived from it (kilo.logs.refresh):
the same files, byte for byte, that ``kilo fetch --host`` writes for the same
boot over the network.

A PATH that does not look like Kilo's boot card is refused unless --force:
it must hold kernel7.img and config.txt, no Raspberry Pi OS files, and some
sign of Kilo (a mind kernel, kilorec/, body.json, body-result.txt).
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

from kilo import EXIT_ERR, EXIT_OK
from kilo import kernel_image as KI
from kilo.kernel_image import DEFAULT_KERNEL, KERNEL_DIR, KERNEL_FILE, KERNEL_NEW, KERNEL_STALE, has_marker
from kilo.log import DEFAULT_DIR_TEXT
from kilo.tools.body_image import IMAGE_FILE, MANIFEST_FILE
from kilo.report import told

RESULT_FILE, RESULT_NEW = "body-result.txt", "body-result.new"  # kernel/mind/flash/cardflash.h
RESULT_MAGIC = "kilo-body-result 1"
REC_DIR = "kilorec"
# What a card holds besides the kernel (KERNEL_FILE, from make -C kernel) and the body (body.bin and body.json,
# from the body build), each from the repository: the boot configuration, and the Pi's firmware at the revision
# Circle pins (kernel/circle/boot/Makefile; make -C kernel boot downloads it). Every write puts each on the card
# whose copy differs; --status names any that differ.
CONFIG_FILE, CONFIG_SOURCE = "config.txt", KERNEL_DIR / "boot" / "config.txt"
FIRMWARE_DIR = KERNEL_DIR / "circle" / "boot"
FIRMWARE = ("bootcode.bin", "start_cd.elf", "fixup_cd.dat", "LICENCE.broadcom")
# The boot count. The mind numbers each boot one above the highest bN... file in kilorec/ (the recorder's
# scan, kernel/mind/record/saver.cpp); a write leaves kilorec/bN.known there, N the highest boot the
# repository's data/ knows, so a fresh card goes on from data/ and a card with newer boots than data/ keeps
# its own count. Nothing deletes it but the next write, which writes the new one.
KNOWN_EXT = ".known"
_KNOWN = re.compile(r"^b(\d+)\.known$")
# What earlier tools and minds left on the card that nothing reads now: every write removes them. The previous
# kernel (git has every kernel), the body images an older mind kept for a rollback (git has every body build:
# to go back, build that commit and write it), the old saving switch.
STALE = KERNEL_STALE + ("body-good.img", "body-good.new", "body-prev.img", "kilorec/SAVE_ON")
PI_OS_SIGNS = ("cmdline.txt", "overlays")  # a Raspberry Pi OS boot partition: never Kilo's
FAT_OWN = ("System Volume Information", ".Trashes", ".fseventsd", ".Spotlight-V100")  # what an empty FAT card holds
MAKE_VAR = re.compile(r"^[A-Z][A-Z0-9_]*=\S*$")
_KRC = re.compile(r"^b(\d+)-s(\d+)\.krc$")
_LOG = re.compile(r"^b(\d+)\.log$")
_BOOT_NAME = re.compile(r"^b(\d+)")


class CardError(Exception):
    pass


# ---- parser ---------------------------------------------------------------------------------

def add_parser(sub: Any) -> None:
    s = sub.add_parser(
        "card", help="update Kilo through its SD card in this laptop's reader: the mind kernel and the body "
                     "firmware (flashed by the mind at its next boot); --status, --fetch read what it left",
        usage="kilo card PATH [NAME=VALUE ...] [--no-build] [--kernel IMG] [--image BIN [--manifest JSON]] "
              "[--no-kernel] [--no-body] [--force] [--out DIR] | PATH --status [--lines N] [--out DIR] | "
              "PATH --fetch [--out DIR]",
        description="PATH is Kilo's SD card (its FAT boot partition) mounted on this laptop. Without --status or "
                    "--fetch: build the mind kernel (make -C kernel, with the NAME=VALUE options, e.g. "
                    "KILO_SOUND=0) and the body firmware (as kilo flash does), check them, and copy them onto "
                    "the card with read-back: config.txt and the Pi's firmware, kernel7.img (no previous one "
                    "kept), body.bin + body.json and the boot count from the recordings folder (--out). Nothing "
                    "else is carried from the old card but the recordings waiting to be fetched: a fresh card "
                    "written so is the same Kilo. At its next boot the Pi runs the new kernel, which flashes the "
                    "body if the body runs another build and writes what happened to body-result.txt. --status "
                    "names the card's files that differ from the source and reads that, the saved log and the "
                    "recordings; --fetch copies every boot the recordings folder (the repository's data/) does not "
                    "hold yet into it, with the card's body-result.txt and body.json, and refreshes its "
                    "index.json (the files kilo fetch --host writes over the network).")
    s.add_argument("path", type=Path, metavar="PATH", help="the card's boot partition, mounted")
    s.add_argument("make_vars", nargs="*", metavar="NAME=VALUE",
                   help="kernel build options for make -C kernel (kernel/Makefile), e.g. KILO_SOUND=0")
    g = s.add_mutually_exclusive_group()
    g.add_argument("--status", action="store_true", help="what the mind left on the card: the body flash's "
                                                         "result, the saved log's last lines, the recordings")
    g.add_argument("--fetch", action="store_true",
                   help=f"copy the card's boots that --out (default {DEFAULT_DIR_TEXT}) does not hold yet")
    s.add_argument("--learn-later", action="store_true",
                   help="--fetch: only copy the boots; what they teach (python -m kilo.logs refresh, ten minutes and "
                        "more) is worked out another time")
    s.add_argument("--out", default=DEFAULT_DIR_TEXT, metavar="DIR",
                   help=f"the recordings folder (default {DEFAULT_DIR_TEXT}): --fetch writes into it; a write "
                        "takes the boot count from it, --status compares the card's with it")
    s.add_argument("--steps", type=Path, metavar="FILE", help=argparse.SUPPRESS)  # card-via-windows.sh: the changes made
    s.add_argument("--space", type=int, metavar="BYTES", help=argparse.SUPPRESS)  # card-via-windows.sh: the partition's size
    s.add_argument("--lines", type=int, default=40, metavar="N", help="--status: the saved log's last N lines")
    s.add_argument("--json", action="store_true",
                   help="what was found (--status), fetched (--fetch) or written, as one JSON object; the words go to stderr")
    s.add_argument("--no-build", action="store_true",
                   help="do not build: the last kernel (kernel/build/kernel7.img) and the last body build "
                        "(~/.cache/kilo-build/body.bin)")
    s.add_argument("--kernel", type=Path, metavar="IMG", help="this kernel image instead of building one")
    s.add_argument("--image", type=Path, metavar="BIN", help="this body.bin instead of building the body")
    s.add_argument("--manifest", type=Path, metavar="JSON", help="the manifest of --image (default: body.json "
                                                                 "next to it)")
    s.add_argument("--no-kernel", action="store_true", help="leave the card's kernel as it is")
    s.add_argument("--no-body", action="store_true", help="leave the card's body firmware as it is")
    s.add_argument("--sketch", type=Path, help=argparse.SUPPRESS)
    s.add_argument("--build-dir", type=Path, help=argparse.SUPPRESS)
    s.add_argument("--firmware", type=Path, help=argparse.SUPPRESS)  # tests: the Pi's firmware from here
    s.add_argument("--force", action="store_true",
                   help="write to a PATH that does not look like Kilo's card, a kernel without the mind kernel's "
                        "marker, or one without this laptop's key")
    s.add_argument("--force-dir", action="store_true", help=argparse.SUPPRESS)  # tests: a plain directory


# ---- what the card is -----------------------------------------------------------------------

def _mounted_fat(path: Path) -> str | None:
    """Why path is not the root of a mounted FAT filesystem, or None."""
    real = path.resolve()
    mounts = Path("/proc/mounts")
    if mounts.exists():  # Linux: the mount table says the filesystem type too
        fstype = None
        try:
            for line in mounts.read_text().splitlines():
                parts = line.split()
                if len(parts) >= 3 and Path(parts[1].replace("\\040", " ")) == real:
                    fstype = parts[2]
        except OSError:
            return None
        if fstype is None:
            return f"{path} is not a mount point (mount the card's boot partition and give its folder)"
        if fstype in ("9p", "drvfs"):  # WSL: a Windows drive (sudo mount -t drvfs E: /mnt/e); its FAT is not visible
            return None
        if fstype not in ("vfat", "msdos"):
            return f"{path} is {fstype}, not FAT: not a Raspberry Pi boot partition"
        return None
    if not os.path.ismount(real):  # macOS /Volumes/NAME, Windows E:\
        return f"{path} is not the top of a mounted drive (give the card's folder itself)"
    return None


def is_fresh(path: Path) -> bool:
    """Whether path holds nothing but what an empty FAT partition has: a new card for Kilo."""
    return path.is_dir() and all(p.name in FAT_OWN for p in path.iterdir())


def check_card(path: Path, force: bool, force_dir: bool = False) -> list[str]:
    """CardError if path is not Kilo's boot card (unless force); the warnings that force let through."""
    if not path.is_dir():
        raise CardError(f"{path}: not a folder (is the card in the reader and mounted?)")
    problems: list[str] = []
    if not force_dir:
        why = _mounted_fat(path)
        if why:
            problems.append(why)
    if is_fresh(path):  # an empty card: the write makes it Kilo's
        if problems and not force:
            raise CardError("; ".join(problems) + "; refusing (--force to write anyway)")
        return problems
    missing = [n for n in (KERNEL_FILE, "config.txt") if not (path / n).is_file()]
    if missing:
        problems.append(f"{path} has no {' or '.join(missing)}: not a Kilo boot card")
    pi_os = [n for n in PI_OS_SIGNS if (path / n).exists()]
    if pi_os:
        problems.append(f"{path} has {' and '.join(pi_os)}: a Raspberry Pi OS card, not Kilo's")
    if not missing:
        signs = [(path / REC_DIR).is_dir(), (path / MANIFEST_FILE).exists(), (path / RESULT_FILE).exists()]
        if not any(signs):
            try:
                with open(path / KERNEL_FILE, "rb") as f:
                    signs.append(has_marker(f.read()))
            except OSError:
                pass
        if not any(signs):
            problems.append(f"{path}/{KERNEL_FILE} is not Kilo's mind kernel and the card has no {REC_DIR}/, "
                            "body.json or body-result.txt: not Kilo's card?")
    if problems and not force:
        raise CardError("; ".join(problems) + "; refusing (--force to write anyway)")
    return problems


# ---- writing --------------------------------------------------------------------------------

def write_verified(path: Path, data: bytes) -> None:
    """data into path, flushed to the card, then read back and compared. On
    Linux the cached pages are dropped first, so the read comes from the
    card; elsewhere it may come from this computer's memory."""
    with open(path, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
        if hasattr(os, "posix_fadvise"):
            os.posix_fadvise(f.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
    back = path.read_bytes()
    if back != data:
        raise CardError(f"{path}: read back {len(back)} bytes, crc32 {zlib.crc32(back):08x}; wrote {len(data)}, "
                        f"crc32 {zlib.crc32(data):08x}: the card did not keep what was written")


def _sync() -> None:
    if hasattr(os, "sync"):
        os.sync()


@dataclass
class CardWrite:
    """The changes a write makes to the card, made as they are listed: ``("write", NAME, TMP)``, the file
    written as TMP, read back and renamed over NAME (a power cut leaves NAME whole, old or new);
    ``("remove", NAME)``, NAME removed if it is there. A write of a file the card already has is not made and
    not listed; a remove is always listed. tools/card-via-windows.sh makes the same list on the card itself
    (--steps)."""
    card: Path
    say: Callable[[str], None] = print
    steps: list[tuple[str, ...]] = field(default_factory=list)
    did: dict[str, Any] = field(default_factory=dict)  # what the write found and did, by its part (--json)

    def tell(self, part: str, facts: dict[str, Any]) -> None:
        """This part of the write is done: kept, and said."""
        self.did[part] = facts
        for line in write_lines(part, facts):
            self.say(line)

    def put(self, name: str, data: bytes, tmp: str | None = None) -> bool:
        """name := data. False if the card has it already."""
        path = self.card / name
        if path.is_file() and path.read_bytes() == data:
            return False
        tmp = tmp or name + ".new"
        path.parent.mkdir(parents=True, exist_ok=True)
        write_verified(self.card / tmp, data)
        os.replace(self.card / tmp, path)
        self.steps.append(("write", name, tmp))
        return True

    def remove(self, name: str) -> bool:
        """name removed; whether it was there."""
        self.steps.append(("remove", name))
        p = self.card / name
        if not p.is_file():
            return False
        p.unlink()
        return True

    def steps_text(self) -> str:
        return "".join(" ".join(s) + "\n" for s in self.steps)


def write_lines(part: str, f: dict[str, Any]) -> list[str]:
    """What a write did in one of its parts (CardWrite.did), in words."""
    if part == "kernel":
        return [f"kernel: wrote {f['path']} ({f['size']} bytes, crc32 {f['crc32']}, read back)" if f["written"] else
                f"kernel: {f['path']} is already this image ({f['size']} bytes); left as it is"]
    if part == "boot_files":
        out = [f"boot files: wrote {', '.join(f['written'])} from the repository (read back)"] if f["written"] else []
        out += [f"boot files: {', '.join(f['same'])} already the repository's"] if f["same"] else []
        return out + ([f"boot files: {', '.join(f['not_here'])} left as they are on the card: the Pi's firmware is not "
                       f"downloaded here ({f['firmware_dir']}; make -C kernel boot)"] if f["not_here"] else [])
    if part == "stale":
        return [f"removed {', '.join(f['removed'])}: nothing reads them (no previous kernel or body image is kept; to go "
                "back, build that commit and write it)"] if f["removed"] else []
    if part == "body":
        old = f["old_result"]
        said = f" (it said: {old.get('outcome', '?')}, {old.get('image', '?')})" if old else ""
        return [f"body: {f['path']} ({f['size']} bytes, crc32 {f['crc32']}) and {MANIFEST_FILE} (build {f['build']}) on the "
                "card, read back"] + ([f"body: removed {RESULT_FILE}{said}: the mind decides afresh at the next boot"]
                                      if f["result_removed"] else [])
    if part == "boot_count":
        if f["next"] is None:
            return [f"boot count: {f['data_dir']} knows no boot; the card counts its own"]
        return [f"boot count: {f['file']}: the next boot is {f['next']} or above the newest the card holds"
                + (f" ({f['data_dir']} knows {f['known']})" if f["known"] != f["next"] - 1 else "")]
    raise ValueError(part)


def install_kernel(w: CardWrite, data: bytes) -> bool:
    """kernel7.img := data, through kernel7.new. False if it was already there."""
    wrote = w.put(KERNEL_FILE, data, KERNEL_NEW)
    w.tell("kernel", {"path": str(w.card / KERNEL_FILE), "size": len(data), "crc32": f"{zlib.crc32(data):08x}",
                      "written": wrote})
    return wrote


def boot_files(firmware_dir: Path | None = None) -> tuple[dict[str, bytes], list[str]]:
    """The boot files the source owns, beside the kernel ({name on the card: bytes}), and the ones it cannot
    give here (the firmware not downloaded: make -C kernel boot)."""
    fw = firmware_dir or FIRMWARE_DIR
    have = {CONFIG_FILE: CONFIG_SOURCE.read_bytes()}
    missing = []
    for n in FIRMWARE:
        try:
            have[n] = (fw / n).read_bytes()
        except OSError:
            missing.append(n)
    return have, missing


def install_boot_files(w: CardWrite, firmware_dir: Path | None = None) -> None:
    have, missing = boot_files(firmware_dir)
    wrote = [n for n, data in have.items() if w.put(n, data)]
    w.tell("boot_files", {"written": wrote, "same": [n for n in have if n not in wrote], "not_here": missing,
                          "firmware_dir": str(firmware_dir or FIRMWARE_DIR)})


def card_known(card: Path) -> list[int]:
    """The boot numbers of the kilorec/bN.known files on the card."""
    rec = card / REC_DIR
    return sorted(int(m.group(1)) for p in (rec.iterdir() if rec.is_dir() else ())
                  if (m := _KNOWN.match(p.name)))


def install_boot_count(w: CardWrite, data_dir: Path) -> int:
    """kilorec/bN.known, N the highest boot data_dir knows (or a higher one the card has already); the others
    removed. N, 0 for none."""
    from kilo.logs import index

    known = index.highest_boot(data_dir)
    on_card = card_known(w.card)
    n = max([known, *on_card])
    if n == 0:
        w.tell("boot_count", {"next": None, "known": known, "file": None, "data_dir": str(data_dir)})
        return 0
    name = f"{REC_DIR}/b{n:05d}{KNOWN_EXT}"
    w.put(name, f"the highest boot {data_dir.name}/ knew when this card was written; the next is numbered above "
                f"it, or above the newest on the card\n".encode())
    for b in on_card:
        if b != n:
            w.remove(f"{REC_DIR}/b{b:05d}{KNOWN_EXT}")
    w.tell("boot_count", {"next": n + 1, "known": known, "file": name, "data_dir": str(data_dir)})
    return n


def read_result(card: Path) -> dict[str, str] | None:
    """body-result.txt's key lines (outcome, image, why, ...) and its log, or None if there is none or it is
    not one."""
    try:
        text = (card / RESULT_FILE).read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    return parse_result(text)


def parse_result(text: str) -> dict[str, str] | None:
    """body-result.txt's text as read_result gives it; None if it is not one."""
    lines = text.splitlines()
    if not lines or lines[0].strip() != RESULT_MAGIC:
        return None
    d: dict[str, str] = {}
    log: list[str] = []
    in_log = False
    for line in lines[1:]:
        if in_log:
            log.append(line.strip())
        elif line.strip() == "log:":
            in_log = True
        else:
            k, sep, v = line.partition(": ")
            if sep:
                d[k.strip()] = v.strip()
    d["log"] = "\n".join(x for x in log if x)
    return d


def install_body(w: CardWrite, data: bytes, m: Any) -> None:
    """body.bin and body.json (body.json removed first and written last, so a manifest never pairs with half an
    image), and body-result.txt removed: the mind decides afresh at the next boot, and an image the last
    result says FAILED is tried once more."""
    from kilo.tools import body_image as BI

    card = w.card
    if not (card / BI.IMAGE_FILE).is_file() or (card / BI.IMAGE_FILE).read_bytes() != data:
        w.remove(BI.MANIFEST_FILE)
        w.put(BI.IMAGE_FILE, data)
    w.put(BI.MANIFEST_FILE, m.to_json().encode())
    old = read_result(card)
    w.remove(RESULT_NEW)
    w.tell("body", {"path": str(card / BI.IMAGE_FILE), "build": f"{m.build:08x}", "size": m.size,
                    "crc32": f"{m.crc32:08x}", "old_result": old, "result_removed": w.remove(RESULT_FILE)})


def kernel_build_id() -> str | None:
    try:
        return (KERNEL_DIR / "build" / "build-id").read_text().strip() or None
    except OSError:
        return None


@dataclass
class Plan:
    kernel: bytes | None = None
    kernel_path: Path | None = None
    body: tuple[bytes, Any] | None = None
    warnings: list[str] = field(default_factory=list)


def check_kernel(data: bytes, path: Path, force: bool, key_path: str | None, say: Callable[[str], None]) -> list[str]:
    """The checks `kilo update` makes (kilo.kernel_image.check_kernel). CardError, or the warnings."""
    from kilo import hostkey

    warnings: list[str] = []
    try:
        key = hostkey.load(key_path)
    except hostkey.HostKeyMissing:
        key = None
        warnings.append("this laptop has no key (kilo key init): the card route needs none, but the network route "
                        "(kilo --host) will refuse this laptop until its key is in kernel/keys/authorized_keys "
                        "and the kernel is rebuilt")
    except hostkey.HostKeyError as e:
        key = None
        warnings.append(f"this laptop's key cannot be used ({e}); the card route needs none")
    errors, more = KI.check_kernel(data, path, force, key)
    if errors:
        raise CardError(errors[0])
    if key is not None and key.public in data:
        say(f"kernel: this laptop's key ({key.fingerprint}) is built in: kilo --host will work from here")
    return more + warnings


def prepare(args: argparse.Namespace, run: Callable[..., Any] = subprocess.run,
            say: Callable[[str], None] = print) -> Plan:
    """Build (or take) and check both images, before the card is touched."""
    from kilo.tools import flash as F

    plan = Plan()
    bad = [v for v in args.make_vars if not MAKE_VAR.match(v)]
    if bad:
        raise CardError(f"not a NAME=VALUE build option: {' '.join(bad)} (e.g. KILO_SOUND=0)")
    if args.no_kernel and args.no_body:
        raise CardError("--no-kernel and --no-body: nothing to write")
    if args.make_vars and (args.no_build or args.kernel is not None or args.no_kernel):
        raise CardError("kernel build options need a kernel build (not with --no-build, --kernel or --no-kernel)")
    if not args.no_kernel:
        if args.kernel is not None:
            path = args.kernel
        else:
            path = DEFAULT_KERNEL
            if not args.no_build:
                F.run_command(["make", "-C", str(KERNEL_DIR), f"-j{os.cpu_count() or 2}", *args.make_vars],
                              "make -C kernel", run, say, error=CardError)
        try:
            data = path.read_bytes()
        except OSError as e:
            hint = " (build it: make -C kernel, or drop --no-build)" if args.kernel is None else ""
            raise CardError(f"cannot read {path}: {e.strerror}{hint}") from None
        plan.warnings += check_kernel(data, path, args.force, getattr(args, "key", None), say)
        plan.kernel, plan.kernel_path = data, path
    if not args.no_body:
        image = args.image
        if image is None and args.no_build:
            image = (args.build_dir or F.DEFAULT_BUILD_DIR) / IMAGE_FILE
            if not image.exists():
                raise CardError(f"no earlier body build at {image}: drop --no-build (or give --image)")
        try:
            plan.body = F.prepare_image(F.image_options(args, image), say=say, run=run)
        except F.FlashError as e:
            raise CardError(f"body: {e}") from None
    return plan


def write_card(card: Path, plan: Plan, data_dir: Path, say: Callable[[str], None] = print,
               firmware_dir: Path | None = None) -> CardWrite:
    """Everything the repository puts on a card, in this order: the boot files, the kernel, the stale files
    removed, the body, the boot count; then flushed. The changes made (CardWrite.steps) and what it found (did)."""
    w = CardWrite(card, say)
    _, missing = boot_files(firmware_dir)
    cannot = [n for n in missing if not (card / n).is_file()]
    if plan.kernel is None and not (card / KERNEL_FILE).is_file():
        cannot.append(KERNEL_FILE)
    if cannot:  # a card the Pi could not boot
        raise CardError(f"the card has no {', '.join(cannot)} and this write would not give it "
                        + ("the kernel (drop --no-kernel)" if cannot == [KERNEL_FILE] else
                           f"them: download the Pi's firmware first (make -C kernel boot)"))
    try:
        install_boot_files(w, firmware_dir)
        if plan.kernel is not None:
            install_kernel(w, plan.kernel)
        w.tell("stale", {"removed": [n for n in STALE if w.remove(n)]})
        if plan.body is not None:
            install_body(w, plan.body[0], plan.body[1])
        install_boot_count(w, data_dir)
        _sync()
    except OSError as e:
        raise CardError(f"writing to {card}: {e}") from None
    return w


def next_boot_text(plan: Plan, built_kernel: bool) -> list[str]:
    out = ["At the next power-on:"]
    if plan.kernel is not None:
        build = kernel_build_id() if built_kernel else None
        out.append("- the Pi starts the new mind kernel" + (f" (build {build})" if build else "")
                   + " (no previous kernel is kept: to go back, build that commit and write it).")
    if plan.body is not None:
        m = plan.body[1]
        out.append(f"- Kilo's eyes stay dark until he is ready, then turn steady green. Before that, about 3 s "
                   f"in, the mind compares body.json (build {m.build:08x}) with the build the body reports. If "
                   "they differ it flashes the body: Kilo's eyes turn steady white and the Pi's green ACT light "
                   "gives two short flashes a second for about 10-20 s while Kilo's board restarts, then his "
                   "eyes turn steady green (it worked, ready). Three quick red flashes first mean it failed; "
                   "three purple flashes (no white) mean refused: battery low, or the files damaged; then "
                   "green, with the old firmware. White that stays, with the ACT light blinking slowly, means "
                   "the board has no working firmware: read the card. The same build: dark, then green. A "
                   "sound as well only if a speaker is connected.")
        out.append(f"- either way the mind writes what happened to {RESULT_FILE} on the card. Afterwards put the "
                   "card back in this laptop and run: kilo card PATH --status")
    return out


# ---- reading what the mind left ------------------------------------------------------------

@dataclass
class BootFiles:
    boot: int
    blocks: list[tuple[int, Path]] = field(default_factory=list)  # (first block seq, file)
    log: Path | None = None

    @property
    def block_bytes(self) -> int:
        return sum(p.stat().st_size for _, p in self.blocks)


def recordings(card: Path) -> dict[int, BootFiles]:
    rec = card / REC_DIR
    boots: dict[int, BootFiles] = {}
    if not rec.is_dir():
        return boots
    for p in rec.iterdir():
        m = _KRC.match(p.name)
        if m:
            boots.setdefault(int(m.group(1)), BootFiles(int(m.group(1)))).blocks.append((int(m.group(2)), p))
            continue
        m = _LOG.match(p.name)
        if m:
            boots.setdefault(int(m.group(1)), BootFiles(int(m.group(1)))).log = p
    for b in boots.values():
        b.blocks.sort()
    return dict(sorted(boots.items()))


def log_tail(path: Path, n: int) -> list[str]:
    """The last n log lines of a saved log ("t_ms L text"; the "M" metrics lines left out)."""
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return []
    return text_tail(text, n)


def text_tail(text: str, n: int) -> list[str]:
    """log_tail of a saved log's text."""
    out: list[str] = []
    for line in text.splitlines():
        t, _, rest = line.partition(" ")
        tag, _, msg = rest.partition(" ")
        if tag == "M" or not t.isdigit():
            continue
        out.append(f"{int(t) / 1000:9.3f} {tag} {msg}")
    return out[-n:] if n > 0 else []


def about(r: dict[str, str] | None, man: Any) -> bool | None:
    """Whether body-result.txt (parse_result) is of the image man (a body_image.Manifest); None: one is not there."""
    if r is None or man is None:
        return None
    return r.get("image") == f"build {man.build:08x} size {man.size} crc32 {man.crc32:08x}"


# What a body-result.txt from before `error:` was in every one said to do, by how its `next boot:` line begins. (Its
# `error:`, where it has one, is only a failed flash's.) The minds that wrote them write no others.
OLD_NEXT_BOOT = (("nothing to do", "nothing"), ("checked again: charge the battery first", "charge"),
                 ("checked again: the mind and the board's image must be of one build", "match"),
                 ("checked again: copy body.bin", "write"), ("not retried", "write"), ("checked again", "again"))


def cure(r: dict[str, str] | None) -> str | None:
    """What puts right what the boot flash check found, by its outcome and error (enum flash_error): "nothing",
    "charge" him, "write" the card again (the image on it is damaged, or it failed), "match" (the board and the mind
    need software of one spec), "again" (it looks again by itself at the next start). None: the file does not say."""
    if r is None:
        return None
    if "next boot" in r:
        return next((todo for said, todo in OLD_NEXT_BOOT if r["next boot"].startswith(said)), None)
    if "error" not in r:
        return None
    error = r["error"]
    if error == "OTHER_PROTOCOL":
        return "match"
    if r.get("outcome") in ("same", "flashed"):
        return "nothing"
    return {"BATTERY": "charge", "FLASHER_BUSY": "again"}.get(error, "write")


CURES = {"nothing": "nothing: the board runs the card's image",
         "charge": "charge him, then switch him off and on",
         "write": "write the card again (kilo card): it is not tried as it is",
         "match": "put matching software on both: kilo update --host IP, or kilo card with his card in the reader",
         "again": "switch him off and on: it looks again"}


def result_lines(r: dict[str, str], man: Any) -> list[str]:
    """body-result.txt (parse_result) as --status and `kilo status --host` show it; man: the card's
    body.json (a body_image.Manifest), None if there is none."""
    of = {None: "", True: " (about the body.json on the card now)",
          False: " (about ANOTHER image than the body.json on the card now)"}[about(r, man)]
    out = [f"{RESULT_FILE}: outcome {r.get('outcome', '?').upper()}{of}"]
    out += [f"  {k}: {r[k]}" for k in ("image", "error", "why", "body before", "body after", "battery", "mind") if k in r]
    if "next boot" in r:
        out.append("  (written by an older build of the mind)")
    if (c := cure(r)) is not None:
        out.append(f"  what to do: {CURES[c]}")
    if r.get("log"):
        out.append("  its log:")
        out += ["    " + x for x in r["log"].splitlines()]
    return out


def card_highest(card: Path) -> int:
    """The highest boot number among kilorec/'s files, as the mind's scan reads them (kernel/mind/record/
    saver.cpp: every bN... name, the boot count's bN.known among them): the card's next boot is one above."""
    rec = card / REC_DIR
    nums = [int(m.group(1)) for p in (rec.iterdir() if rec.is_dir() else ())
            if not p.name.endswith(".tmp") and (m := _BOOT_NAME.match(p.name))]
    return max(nums, default=0)


def source(card: Path, data_dir: Path | None, firmware_dir: Path | None = None) -> dict[str, Any]:
    """Where the card differs from what the repository would write: the boot files, the stale files, the boot
    count against data_dir (None: not compared)."""
    have, not_here = boot_files(firmware_dir)
    files = {n: (card / n).read_bytes() if (card / n).is_file() else None for n in have}
    d: dict[str, Any] = {"missing": [n for n, data in files.items() if data is None],
                         "differs": [n for n, data in files.items() if data is not None and data != have[n]],
                         "not_compared": not_here, "stale": [n for n in STALE if (card / n).exists()], "boot_count": None}
    if data_dir is not None:
        from kilo.logs import index

        known, top = index.highest_boot(data_dir), card_highest(card)
        d["boot_count"] = {"next": top + 1, "known": known, "data_dir": str(data_dir), "behind": top < known}
    return d


def source_lines(d: dict[str, Any]) -> list[str]:
    out = [f"{n}: MISSING (the repository's: kilo card writes it)" for n in d["missing"]]
    out += [f"{n}: DIFFERS from the repository's (the next kilo card write replaces it)" for n in d["differs"]]
    if d["not_compared"]:
        out.append(f"{', '.join(d['not_compared'])}: not compared: the Pi's firmware is not downloaded here (make -C kernel boot)")
    if d["stale"]:
        out.append(f"{', '.join(d['stale'])}: left from before; nothing reads them (the next write removes them)")
    if (b := d["boot_count"]) is not None:
        line = f"boot count: the next boot is {b['next']} ({b['data_dir']} knows boots up to {b['known']})"
        if b["behind"]:
            again = f"boot {b['known']}" if b["next"] == b["known"] else f"boots {b['next']}-{b['known']}"
            line += f": BEHIND: {again} would be numbered again (the next kilo card write sets the count)"
        out.append(line)
    return out


def space(partition: int) -> dict[str, float]:
    """How long a run the card's partition of this many bytes keeps, at the table of streams' rates."""
    from kilo import streams

    pictures, bare = streams.card_minutes(partition)
    return {"partition_bytes": partition, "recordings_bytes": streams.card_room(partition), "minutes": pictures,
            "bytes_per_s": sum(streams.rates().values()), "minutes_without_camera": bare}


def space_line(d: dict[str, float]) -> str:
    return (f"room: the partition is {d['partition_bytes'] / 1048576:.0f} MB, {d['recordings_bytes'] / 1048576:.0f} MB of it "
            f"for recordings: about {d['minutes']:.0f} minutes between two fetches with the camera's pictures "
            f"({d['bytes_per_s'] / 1000:.0f} KB/s; after that they are left out and the rest goes on), "
            f"{d['minutes_without_camera'] / 60:.0f} hours without a camera")


def status(card: Path, lines: int = 40, data_dir: Path | None = None, firmware_dir: Path | None = None,
           partition: int | None = None) -> dict[str, Any]:
    """What is on the card: what the repository wrote, and what the mind left."""
    from kilo.tools import body_image as BI

    img = (card / KERNEL_FILE).read_bytes() if (card / KERNEL_FILE).is_file() else None
    d: dict[str, Any] = {
        "kernel": None if img is None else {"size": len(img), "crc32": f"{zlib.crc32(img):08x}", "mind": has_marker(img)},
        "source": source(card, data_dir, firmware_dir), "body_json": None, "body_json_error": None, "body_bin_error": None}
    man = None
    try:
        man = BI.Manifest.from_json((card / BI.MANIFEST_FILE).read_text())
        d["body_json"] = {"build": f"{man.build:08x}", "size": man.size, "crc32": f"{man.crc32:08x}"}
        BI.check_image((card / BI.IMAGE_FILE).read_bytes(), man)
    except (OSError, BI.ImageError) as e:
        if man is not None:
            d["body_bin_error"] = str(e)
        elif isinstance(e, BI.ImageError):
            d["body_json_error"] = str(e)
    r = read_result(card)
    d["body_result"], d["body_result_there"] = r, (card / RESULT_FILE).exists()
    d["body_result_about_it"], d["body_result_cure"] = about(r, man), cure(r)
    d["room"] = None if partition is None else space(partition)
    boots = recordings(card)
    d["recordings_folder"] = (card / REC_DIR).is_dir()
    d["boots"] = [{"boot": b.boot, "files": len(b.blocks), "bytes": b.block_bytes, "log": str(b.log) if b.log else None}
                  for b in boots.values()]
    last = next((b for b in reversed(list(boots.values())) if b.log), None)
    d["log_tail"] = None
    if last is not None and lines > 0:
        d["log_tail"] = {"boot": last.boot, "path": str(last.log), "lines": log_tail(last.log, lines)}  # type: ignore[arg-type]
    return d


def status_lines(d: dict[str, Any]) -> list[str]:
    from kilo.tools import body_image as BI

    k, b, man = d["kernel"], d["body_json"], None
    out = ["kernel7.img: MISSING: the Pi cannot boot this card" if k is None else
           f"kernel7.img: {k['size']} bytes, crc32 {k['crc32']}, " + ("the mind kernel" if k["mind"] else "NOT the mind kernel")]
    out += source_lines(d["source"])
    if d["body_json_error"] is not None:
        out.append(f"body.json: unreadable ({d['body_json_error']})")
    elif b is None:
        out.append("body.json: none: no body firmware on the card (the mind flashes nothing)")
    else:
        man = BI.Manifest(build=int(b["build"], 16), size=b["size"], crc32=int(b["crc32"], 16))
        bad = d["body_bin_error"]
        out.append(f"body.json: build {b['build']}, {b['size']} bytes, crc32 {b['crc32']}; "
                   + ("body.bin matches it" if bad is None else f"body.bin does NOT match it: {bad}"))
    if d["body_result"] is not None:
        out += result_lines(d["body_result"], man)
    elif d["body_result_there"]:
        out.append(f"{RESULT_FILE}: there, but not a result file the mind wrote")
    elif b is not None:
        out.append(f"{RESULT_FILE}: none: the Pi has not booted from this card since kilo card wrote it (or it "
                   "could not write to the card)")
    if d["room"] is not None:
        out.append(space_line(d["room"]))
    if not d["boots"]:
        out.append(f"{REC_DIR}/: " + ("no recordings yet" if d["recordings_folder"] else "none"))
        return out
    out.append(f"{REC_DIR}/: recordings of {len(d['boots'])} boots "
               "(kilo card PATH --fetch copies them):")
    out += [f"  boot {x['boot']}: {x['files']} block files, {x['bytes'] / 1048576:.1f} MB" + (", a saved log" if x["log"] else "")
            for x in d["boots"]]
    if (t := d["log_tail"]) is not None:
        out.append(f"the last {len(t['lines'])} lines of boot {t['boot']}'s saved log ({t['path']}):")
        out += ["  " + x for x in t["lines"]]
    return out


@dataclass
class Fetched:
    """What a fetch from the card did (--json)."""
    written: list[Path] = field(default_factory=list)
    had: list[int] = field(default_factory=list)       # boots the folder holds whole already: left as they are
    clash: list[int] = field(default_factory=list)     # another boot of the same number is there: refused
    index: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {"written": [str(p) for p in self.written], "had": self.had, "clash": self.clash, "index": self.index}


def fetch(card: Path, out: Path, say: Callable[[str], None] = print, maps: Path | None = None) -> Fetched:
    """Every boot on the card that the folder does not hold whole yet, in the folder's layout
    (kilo.recordings: rec-card-bN.krec, kilo-card-bN.log, a run-bN-... file per run): the same files
    ``kilo fetch --host`` writes for the same boot. A boot the folder has is left as it is; one of the same
    number that is another boot (a card whose numbering started again) is refused, saying so. The card's map
    (kilomap/map.kmap) is backed up in `maps` (kilo.recordings.MAP_DIR), never in the folder."""
    from kilo import recordings as R

    did = Fetched()
    boots = recordings(card)
    for b in boots.values():
        if R.have_boot(out, b.boot):
            first = R.first_block(b.blocks[0][1].read_bytes()) if b.blocks else b""
            (did.clash if first and not R.same_boot(out, b.boot, first) else did.had).append(b.boot)
            continue
        data = b"".join(p.read_bytes() for _, p in b.blocks) if b.blocks else None
        log = b.log.read_bytes() if b.log is not None else None
        w = R.write_boot(out, b.boot, data, log)
        did.written += w.paths
        for line in w.lines:
            say(line)
    if did.had:
        say(f"already in {out}, left as they are: {R.ranges(did.had)}")
    for n in did.clash:
        say(f"boot {n}: NOT fetched: {R.boot_file(out, n)} is another boot of the same number (the card's "
            f"boot numbers started again?); fetch this card into another folder: --out DIR")
    if not boots:
        say(f"no recordings on {card} ({REC_DIR}/ is empty or missing)")
    fetched = {b: "card" for b in boots if R.boot_file(out, b) in did.written}
    if boots and not did.clash:  # a card numbered afresh: its newest boot is not the folder's of that number
        got = {n: (card / n).read_bytes() if (card / n).is_file() else None for n in R.CARD_FILES}
        for line in R.write_card_files(out, max(boots), got):
            say(line)
    if (card / R.MAP_ON_CARD).is_file():  # (his map: backed up outside the repository, and left on the card)
        for line in R.keep_map((card / R.MAP_ON_CARD).read_bytes(), max(boots, default=0), maps):
            say(line)
    if out.is_dir():
        from kilo.logs import index

        did.index = index.refresh(out, fetched)
        say(f"index: {did.index}")
    return did


# ---- the command ----------------------------------------------------------------------------

def cmd_card(args: argparse.Namespace, run: Callable[..., Any] = subprocess.run) -> int:
    """With --json what was found or done goes to stdout as one object, and what is said on the way to stderr."""
    return told(args.json, lambda did: _card(args, run, did.update))


def _card(args: argparse.Namespace, run: Callable[..., Any], give: Callable[[dict[str, Any]], None]) -> int:
    card: Path = args.path
    try:
        warnings = check_card(card, args.force, args.force_dir)
    except CardError as e:
        print(f"kilo card: {e}", file=sys.stderr)
        return EXIT_ERR
    for w in warnings:
        print(f"kilo card: warning: {w} (--force)", file=sys.stderr)
    if args.status or args.fetch:
        if args.make_vars:
            print("kilo card: build options are for writing the card, not --status or --fetch", file=sys.stderr)
            return EXIT_ERR
        if args.status:
            size = args.space
            if size is None and _mounted_fat(card) is None:  # (a folder's file system is not the card's)
                size = shutil.disk_usage(card).total
            d = status(card, args.lines, Path(args.out).expanduser(), args.firmware, size)
            give(d)
            if not args.json:
                print("\n".join(status_lines(d)))
            return EXIT_OK
        out = Path(args.out).expanduser()
        try:
            did = fetch(card, out)
        except OSError as e:
            print(f"kilo card --fetch: {e}", file=sys.stderr)
            return EXIT_ERR
        from kilo.logs import card as run_card
        from kilo.logs import refresh

        if args.learn_later:
            print("what they teach is still to be worked out: python -m kilo.logs refresh")
        else:
            refresh.after_fetch(out)
            run_card.print_new(did.written)
        give(did.to_dict())
        return EXIT_ERR if did.clash else EXIT_OK
    try:
        plan = prepare(args, run=run)
        for w in plan.warnings:
            print(f"kilo card: warning: {w}", file=sys.stderr)
        w = write_card(card, plan, Path(args.out).expanduser(), firmware_dir=args.firmware)
        if args.steps is not None:
            args.steps.write_text(w.steps_text())
    except CardError as e:
        print(f"kilo card: {e}", file=sys.stderr)
        return EXIT_ERR
    give({**w.did, "steps": w.steps, "warnings": warnings + plan.warnings})
    built = plan.kernel is not None and args.kernel is None and not args.no_build
    print("\n".join(next_boot_text(plan, built)).replace("kilo card PATH", f"kilo card {card}"))
    print(f"Unmount (eject) {card} before taking the card out.")
    return EXIT_OK
