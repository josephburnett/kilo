"""``kilo camera``: Kilo's camera, over --host (a C++ mind).

    kilo camera [status] --host IP [--json]   whether there is one, its format, the frames so far, its errors
    kilo camera snap --host IP [-o FILE]      the newest frame as a PNG
    kilo camera stream --host IP [--fps N] [--for S] [--dir DIR]
                                              frame after frame as numbered PNGs, with index.csv (file, seq,
                                              t_us: the mind's clock at the frame's end), and the rate reached

Without -o and --dir they go to ~/kilo-logs/camera/. A path inside the repository is refused: pictures
never go there. The mind sends raw frames; the colours are worked out here (kilo.camera).
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

from kilo import EXIT_ERR, EXIT_OK, camera
from kilo.hostlink import HostRefused, enum_name
from kilo.protocol import kilo_protocol as P

ACTIONS = ("status", "snap", "stream")
STREAM_S = 10.0
POLL_S = 0.01  # between two asks for a frame that is not there yet
FIRST_WAIT_S = 3.0  # a camera that has just started

ERROR_TEXT = {
    P.CameraError.NONE: "",
    P.CameraError.POWER: "the Pi's firmware did not switch the camera receiver's power on",
    P.CameraError.BUS_STUCK: "the camera's I2C lines do not idle high (the ribbon?)",
    P.CameraError.NO_ANSWER: "nothing answers at the sensor's address (the ribbon?)",
    P.CameraError.WRONG_SENSOR: "a chip that is not an OV5647 answers",
    P.CameraError.FORMAT: "the driver took another picture size than asked for",
    P.CameraError.START: "the sensor or the receiver did not start",
    P.CameraError.NO_FRAMES: "it was started, but no whole frame arrives",
}


def add_parser(sub: Any) -> None:
    s = sub.add_parser("camera", help="Kilo's camera over --host: status, snap, stream",
                       description="Kilo's camera on a C++ mind: how it is, one picture, or a stream of them, "
                                   "as PNG files (default folder: ~/kilo-logs/camera/).")
    s.add_argument("action", nargs="?", choices=ACTIONS, default="status")
    s.add_argument("-o", "--out", type=Path, default=None, metavar="FILE", help="snap: the PNG to write")
    s.add_argument("--dir", type=Path, default=None, help="stream: the folder to write to (made if missing)")
    s.add_argument("--fps", type=float, default=None, help="stream: at most this many frames a second")
    s.add_argument("--for", type=float, default=STREAM_S, dest="seconds", metavar="S",
                   help=f"stream: for this long (default {STREAM_S:g} s)")
    s.add_argument("--json", action="store_true", help="status: as JSON")


def status_dict(st: Any) -> dict[str, Any]:
    d = P.to_dict(st)
    d["now"]["state"] = enum_name(P.CameraState, st.now.state).lower()
    d["now"]["error"] = enum_name(P.CameraError, st.now.error).lower()
    d["now"]["format"] = enum_name(P.CameraFormat, st.now.format)
    d["age_ms"] = st.clock_ms - st.frame_ms if st.seq else None  # of the newest whole frame
    return d


def status_lines(d: dict[str, Any]) -> list[str]:
    """status_dict in words."""
    n = d["now"]
    line = f"camera      {n['state']}"
    if n["error"] != "none":
        line += f": {ERROR_TEXT.get(P.CameraError.__members__.get(n['error'].upper()), n['error'])}"
    if n["sensor"]:
        line += f"  sensor id 0x{n['sensor']:04x}"
    if n["format"] == "NONE":
        return [line]
    out = [line + f"  {n['width']}x{n['height']} {n['format']} at {n['fps']}/s"]
    out.append("frames      none yet" if d["age_ms"] is None else
               f"frames      {d['frames']} whole (first {d['first_ms'] / 1000:.2f} s after the mind's start), newest "
               f"seq {d['seq']}, {d['age_ms']} ms old")
    out.append(f"            dropped {d['dropped']}  short {d['short_frames']}  with errors {d['rx_errors']}  status bits "
               f"0x{d['rx_status']:x}  interrupts {d['interrupts']} (longest {d['isr_max_us']} us)  longest hold "
               f"{d['hold_max_us']} us")
    return out


def _stamp() -> str:
    return time.strftime("%Y%m%d-%H%M%S")


class NoCamera(Exception):
    pass


def _next(hl: Any, after: int, wait: float) -> Any:
    """The newest frame above seq after, or None after wait seconds with none; NoCamera if there will be none."""
    end = time.monotonic() + wait
    while True:
        f = hl.camera_frame(after)
        if f.result == P.CameraFetchResult.OK:
            return f
        if f.result == P.CameraFetchResult.NO_CAMERA:
            raise NoCamera
        if time.monotonic() >= end:
            return None
        time.sleep(POLL_S)


def _picture(f: Any) -> Any:
    if f.format != P.CameraFormat.GBRG10P:
        raise ValueError(f"the mind sends format {f.format}, which this laptop does not know: update the checkout")
    return camera.to_rgb(camera.unpack(f.data, f.width, f.height))


def _snap(args: argparse.Namespace, hl: Any) -> int:
    if args.out is not None:
        camera.check_outside_repo(args.out)
    f = _next(hl, 0, FIRST_WAIT_S)
    if f is None:
        print("kilo camera snap: the camera has started but no frame has come", file=sys.stderr)
        return EXIT_ERR
    path = args.out or camera.DEFAULT_DIR / f"{_stamp()}-seq{f.seq}.png"
    camera.write_png(path, _picture(f))
    print(f"{path}  {f.width}x{f.height}  seq {f.seq}, at {f.t_us / 1e6:.3f} s of the mind's clock")
    return EXIT_OK


def _stream(args: argparse.Namespace, hl: Any) -> int:
    if (args.fps is not None and args.fps <= 0) or args.seconds <= 0:
        print("kilo camera stream: --fps and --for are above 0", file=sys.stderr)
        return EXIT_ERR
    folder = camera.check_outside_repo(args.dir or camera.DEFAULT_DIR / f"stream-{_stamp()}")
    folder.mkdir(parents=True, exist_ok=True)
    n = size = seq = first = 0
    start = time.monotonic()
    due = start
    with open(folder / "index.csv", "w", encoding="ascii") as index:
        index.write("file,seq,t_us\n")
        try:
            while time.monotonic() - start < args.seconds:
                if args.fps is not None:
                    time.sleep(max(0.0, due - time.monotonic()))
                    due = max(due, time.monotonic() - 1 / args.fps) + 1 / args.fps
                f = _next(hl, seq, FIRST_WAIT_S)
                if f is None:
                    print(f"kilo camera stream: no new frame for {FIRST_WAIT_S:g} s", file=sys.stderr)
                    break
                n, size, seq, first = n + 1, size + len(f.data), f.seq, first or f.seq
                name = f"{n:06d}.png"
                camera.write_png(folder / name, _picture(f))
                index.write(f"{name},{f.seq},{f.t_us}\n")
        except KeyboardInterrupt:
            pass
    took = time.monotonic() - start
    print(f"{folder}  {n} frames in {took:.1f} s: {n / took:.2f} frames/s, {size / took / 1000:.0f} kB/s")
    if n:
        print(f"seq {first} to {seq}: the camera sent {seq - first + 1}, {n} of them fetched")
    return EXIT_OK if n else EXIT_ERR


def cmd_camera(args: argparse.Namespace, hl: Any) -> int:
    try:
        if args.action == "snap":
            return _snap(args, hl)
        if args.action == "stream":
            return _stream(args, hl)
        st = hl.camera()
    except HostRefused as e:
        if e.code in (P.HostResultCode.UNKNOWN_TYPE, P.HostResultCode.UNSUPPORTED):
            print("kilo camera: the mind on Kilo has no camera code yet: update it first", file=sys.stderr)
            return EXIT_ERR
        raise
    except NoCamera:
        print("\n".join(status_lines(status_dict(hl.camera()))), file=sys.stderr)
        return EXIT_ERR
    except (ValueError, OSError) as e:
        print(f"kilo camera {args.action}: {e}", file=sys.stderr)
        return EXIT_ERR
    d = status_dict(st)
    print(json.dumps(d, indent=2) if args.json else "\n".join(status_lines(d)))
    return EXIT_OK
