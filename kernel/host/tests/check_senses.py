"""For kernel/host/test.sh: what he senses is whole in the recording of a run with the real board core and the camera.

    check_senses.py RECORDING

The motion sensor's raw sample of every tick of the board's, standing and walking, each with its tick and its time; how
still he is and how far off what is ahead of him is, the same when the stage runs over the recording; how the camera
exposed; what one source should read by the others and what is left (the checks of cross/), the same over the recording. What each costs is printed: bytes a second in the recording, on the link, and the time it took."""

import sys
from pathlib import Path

from kilo.logs import card, events, stages
from kilo.logs.pictures import exposure
from recorded import P, Run

K, LONG = P.WalkRecord, P.WalkRecordLongHeader.SIZE
data = Path(sys.argv[1]).read_bytes()
r = Run(sys.argv[1])
r.link_is_clean()
r.some("WALK_END", ok=1, streamed=1)
s = r.s

raw = [(f.t_us, f.msg) for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.ImuRaw)]
tel = [(f.t_us, f.msg) for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.Telemetry)]
ticks = [m.tick for _, m in raw]
assert ticks == list(range(ticks[0], ticks[0] + len(ticks))) and len(ticks) > 500, "a sample of every tick, in order"
assert tel[-1][1].tick - ticks[-1] <= 0 and tel[0][1].tick <= ticks[0] < tel[0][1].tick + P.TICK_HZ, "from the start to the end"
assert all(m.taken == len(m.samples) == 2 for _, m in raw), "both samples of every tick"
assert all(abs((x.accel_x**2 + x.accel_y**2 + x.accel_z**2) ** 0.5 - 16384) < 20 for _, m in raw for x in m.samples), "a g, as the sensor gave them"
steps = {b.tick - a.tick for (_, a), (_, b) in zip(tel, tel[1:])}
assert steps >= {1, 2}, f"TELEMETRY at rest and in a walk: {steps}"
late = [t - raw[0][0] - (m.tick - ticks[0]) * P.TICK_MS * 1000 for t, m in raw]
assert max(late) - min(late) < 2 * P.TICK_MS * 1000, "each with its time"
c = card.of_stream(s)
missed = next(h for h in c["health"] if h["what"] == "motion samples missed")
assert missed["count"] == 0 and missed["of"] == len(raw), missed

r.none("START", walk_format=lambda f: f != P.HOST_WALK_FORMAT)
assert r.some("START")[0]["walk_format"] >= 19 and s.rec.must_sense, "its format says that he records what he senses"
again = stages.report(data)
assert again["senses"] and not again["unlike"], again["unlike"][:5]
assert again["records"]["STILL"] > 3 and again["records"]["RANGE"] >= 1, again["records"]
n = again["records"]
assert n["TILT_EXPECTED"] >= 2 * (n["BOARD_CLOCK"] - 2) and n["BOARD_CLOCK"] > 8 and n["TILT_RESIDUAL"] >= n["TILT_EXPECTED"], n
assert n["JOINTS_EXPECTED"] == n["JOINTS_RESIDUAL"] >= 2 and n["SIGHT_EXPECTED"] > 50, n
off = [x / 16 for j in s.of(K.JOINTS_RESIDUAL) for x in j.rec.off if x != -32768]
print(f"joints: {len(off)} held to their keys, the worst {max(map(abs, off)):.2f} deg off with the board's balance on")
assert max(map(abs, off)) < 0.2, "the board drives the joints where the keys have them"
assert stages.report(data, {"loops.still.held_dps": 0.0})["unlike"], "other numbers, another stillness: it is compared"

x = exposure(s)
assert x and x["changes"] >= 3 and x["unanswered"] == 0 and x["shutter_ms"][0] < x["shutter_ms"][1], x
assert [e.seq for e in events.exposures(s)] == sorted({e.seq for e in events.exposures(s)})

counted = r.some("CAMERA_COUNTERS", short_frames=0, rx_errors=0)
assert len(counted) == 1 and counted[0]["frames"] > 0, counted

span = (raw[-1][0] - raw[0][0]) / 1e6
print(f"over {span:.1f} s:")
for name, n, size in (("IMU_RAW", len(raw), 6 + 2 + P.ImuRaw.MIN_LEN + 2 * P.ImuSample.SIZE), ("STILL", len(s.of(K.STILL)), LONG + P.RecStill.SIZE),
                      ("RANGE", len(s.of(K.RANGE)), LONG + P.RecRange.SIZE), ("EXPOSURE", len(s.of(K.EXPOSURE)), LONG + P.RecExposure.SIZE)):
    print(f"  {name}: {n} records of {size} B, {n * size / span:.0f} B/s in the recording")
print(f"  the whole recording: {sum(b.used for b in s.blocks) / span:.0f} B/s")
