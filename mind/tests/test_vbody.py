"""The virtual body's dispatch contract, driven synchronously, and its pty."""

import os
import time

from kilo.link import consts
from kilo.protocol import kilo_link_codec as C
from kilo.protocol import kilo_protocol as P
from kilo.vbody.sim import VirtualBody, open_pty

EV = consts.EventCode
S = P.AckStatus
R = P.GoalRefusedReason


def test_reboot_starts_a_new_epoch():
    """Boot epoch: each reboot starts at the last epoch + 1,
    skipping 0, HELLO reports it, and a goal from before the reboot is STALE."""
    from kilo.vbody.sim import boot_epoch

    assert [boot_epoch(e) for e in (0, 1, 41, 254, 255)] == [1, 2, 42, 255, 1]
    vb = VirtualBody()
    assert vb.epoch == 0  # first power-on: the fresh body of the link harness
    seen = [vb.epoch]
    for _ in range(300):  # never the same epoch twice in a row, never 0, wraps
        vb.reboot(P.ResetCause.WARM_UNEXPECTED, boot_delay=0)
        assert vb.epoch not in (0, seen[-1])
        seen.append(vb.epoch)
    assert 255 in seen and seen[seen.index(255) + 1] == 1
    hello = [p for t, _, p in vb.take_sent() if t == P.MsgId.HELLO][-1]
    assert vb.msgs.unpack(P.MsgId.HELLO, hello).epoch == vb.epoch
    old = vb.epoch
    vb.reboot(P.ResetCause.REQUESTED, boot_delay=0)
    assert vb.epoch == boot_epoch(old)


def test_a_frame_each_way_on_a_pty():
    transport, path, slave = open_pty()
    vb = VirtualBody(transport).start()
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
    os.set_blocking(fd, False)
    try:
        os.write(fd, C.build_frame(P.MsgId.PING, 7, P.Ping(token=0xBEEF).pack()))
        dec, got, end = C.StreamDecoder(check_type=True), [], time.monotonic() + 5
        while P.MsgId.PONG not in [f.type for f in got] and time.monotonic() < end:
            try:
                got += dec.feed(os.read(fd, 256))
            except BlockingIOError:
                time.sleep(0.005)
        assert all(isinstance(f, C.Frame) for f in got)
        assert P.MsgId.HELLO in [f.type for f in got]  # the boot's
        pong, = [P.decode_payload(f.type, f.payload) for f in got if f.type == P.MsgId.PONG]
        assert pong.token == 0xBEEF
    finally:
        vb.stop()
        os.close(fd)
        transport.close()
        os.close(slave)


# ---- the dispatch contract, synchronously ------------------------------------------------

class Sync:
    """A VirtualBody without a transport or thread, driven by process()."""

    def __init__(self, **kw):
        self.vb = VirtualBody(None, **kw)
        self.vb.take_sent()
        self.now = 100.0
        self.seq = 0

    def send(self, name, seq=None, **fields):
        cls = P.MESSAGES[P.MsgId[name]]
        return self.raw(cls.ID, cls(**fields).pack() if fields or cls.MAX_LEN == 0 else cls().pack(), seq)

    def raw(self, type, payload, seq=None):
        seq = self.next_seq() if seq is None else seq
        self.vb.process(C.build_frame(type, seq, payload), self.now)
        return [(t, P.decode_payload(t, p)) for t, _, p in self.vb.take_sent()]

    def next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        return self.seq


def acks(out):
    return [(m.type, m.status) for t, m in out if t == P.MsgId.ACK]


def events(out):
    return [(m.code, m.arg) for t, m in out if t == P.MsgId.EVENT]


def refused(type, reason):
    return (EV.GOAL_REFUSED, (type << 8) | reason)


def test_contract_a_watchdog_arms_and_link_restored():
    s = Sync()
    assert not s.vb.wd_armed
    s.raw(0x7D, b"")  # even an unknown type is a CRC-valid frame
    assert s.vb.wd_armed
    s.vb._tick(s.now + 0.6)
    assert s.vb.wd_stage == 1 and s.vb.epoch == 1
    assert (EV.WATCHDOG, 0) in events([(t, P.decode_payload(t, p)) for t, _, p in s.vb.take_sent()])
    s.now += 0.7
    assert events(s.send("HEARTBEAT")) == [(EV.LINK_RESTORED, 0)]
    assert s.vb.wd_stage == 0


def test_contract_b_unknown_type():
    s = Sync()
    assert acks(s.raw(0x7D, b"\x01")) == [(0x7D, S.UNKNOWN_TYPE)]


def test_contract_c_bad_length():
    s = Sync()
    assert acks(s.raw(P.MsgId.PING, b"\x01")) == [(P.MsgId.PING, S.BAD_LEN)]
    assert acks(s.raw(P.MsgId.CAL_SET, b"")) == [(P.MsgId.CAL_SET, S.BAD_LEN)]
    out = s.raw(P.MsgId.SET_POSTURE, b"\x00")
    assert acks(out) == [] and events(out) == [refused(P.MsgId.SET_POSTURE, R.BAD_LEN)]
    assert s.raw(P.MsgId.TELEMETRY, b"\x00") == []  # body->Pi type: ignored


def test_contract_d_goals():
    s = Sync()
    M = P.MsgId
    assert s.send("HEARTBEAT") == []
    assert s.send("SET_POSTURE", epoch=0, posture=P.Posture.STAND) == []
    assert s.vb.posture == "STAND"
    assert events(s.send("SET_POSTURE", epoch=0, posture=7)) == [refused(M.SET_POSTURE, R.BAD_ARG)]
    assert s.send("SET_POSTURE", epoch=0, posture=P.Posture.STANCE) == []  # the IK standing posture
    assert s.vb.posture == "STANCE"
    s.now += 1.1
    assert events(s.send("SET_POSTURE", epoch=9, posture=P.Posture.SIT)) == [refused(M.SET_POSTURE, R.STALE)]
    # rate limit: one GOAL_REFUSED per type per second
    assert s.send("SET_POSTURE", epoch=9, posture=P.Posture.SIT) == []
    assert s.send("SET_POSTURE", epoch=9, posture=P.Posture.REST) == []  # REST is never stale
    assert s.vb.posture == "REST"
    cls = P.MESSAGES[M.SET_EYES]  # the eyes: kept, never refused
    assert events(s.raw(cls.ID, cls(led_mask=0x3F, g=0x30).pack())) == []
    assert s.vb.eyes == (0x3F, 0, 0x30, 0)
    # SET_BODY_POSE is accepted; POSE (a stream: never acked) is refused STALE for another epoch
    assert events(s.raw(M.SET_BODY_POSE, P.SetBodyPose().pack())) == []
    assert events(s.raw(M.POSE, P.Pose(epoch=9, tick=s.vb.tick + 2, leg=[0, 304] * 4).pack())) == [
        refused(M.POSE, R.STALE)]
    assert s.send("BEEP", notes=[P.Note(note=12, dur_10ms=10)]) == []
    # SET_BALANCE: accepted silently, BAD_ARG out of range, never stale.
    assert s.send("SET_BALANCE", enable=1, kp_q8=128, kd_ms=30, deadband_deg=2, max_corr_deg=15) == []
    assert s.vb.balance["enable"] == 1
    assert events(s.send("SET_BALANCE", enable=1, kp_q8=128, kd_ms=30, deadband_deg=2, max_corr_deg=31)) == [
        refused(M.SET_BALANCE, R.BAD_ARG)]
    assert s.vb.balance["max_corr_deg"] == 15
    s.now += 1.1
    s.vb.batt_level = P.BatteryLevel.LOW
    assert events(s.send("SET_POSTURE", epoch=0, posture=P.Posture.SIT)) == [refused(M.SET_POSTURE, R.LOW_BATT)]
    assert s.send("SET_POSTURE", epoch=0, posture=P.Posture.LIMP) == []
    u = Sync(config_state=P.ConfigState.DEFAULTED)
    assert events(u.send("SET_POSTURE", epoch=0, posture=P.Posture.STAND, flags=1)) == [
        refused(M.SET_POSTURE, R.UNCALIBRATED)]
    assert u.send("SET_POSTURE", epoch=0, posture=P.Posture.SIT) == []


def test_contract_d_head():
    """SET_HEAD in the body's order: BAD_ARG, release
    never stale, STALE, FALLEN, LOW_BATT; the hold lapses after HEAD_HOLD_MS
    and on an epoch bump; TELEMETRY HEAD_HELD and the PI_HOLD head owner."""
    s = Sync()
    M = P.MsgId
    s.send("SET_POSTURE", epoch=0, posture=P.Posture.STAND)
    hold = dict(mode=P.HeadMode.HOLD, pan=30 * 16, tilt=-10 * 16, tail=-32768, max_speed_dps=120)
    assert events(s.send("SET_HEAD", epoch=0, **{**hold, "mode": 2})) == [refused(M.SET_HEAD, R.BAD_ARG)]
    s.now += 1.1
    assert events(s.send("SET_HEAD", epoch=3, **hold)) == [refused(M.SET_HEAD, R.STALE)]
    assert s.vb.head_until is None
    assert s.send("SET_HEAD", epoch=0, **hold) == []
    assert s.vb.head_until is not None
    s.vb._send_telemetry(s.now)
    tel = [P.decode_payload(t, p) for t, _, p in s.vb.take_sent() if t == M.TELEMETRY]
    assert tel[-1].flags & P.TelemetryFlags.HEAD_HELD and tel[-1].owners >> 4 == P.Owner.PI_HOLD
    assert s.send("SET_HEAD", epoch=9, mode=P.HeadMode.RELEASE) == []  # never stale
    assert s.vb.head_until is None
    # Lapses without a refresh (the watchdog kept out of the way).
    s.vb.params[P.ParamId.WD_STOP_MS] = 5000
    s.vb.params[P.ParamId.WD_REST_MS] = 10000
    s.send("SET_HEAD", epoch=0, **hold)
    s.vb._tick(s.now + P.HEAD_HOLD_MS / 1000.0 - 0.05)
    assert s.vb.head_until is not None
    s.vb._tick(s.now + P.HEAD_HOLD_MS / 1000.0 + 0.01)
    assert s.vb.head_until is None
    # An epoch bump (a fall) releases it; while fallen SET_HEAD and postures
    # but LIMP are refused FALLEN.
    s.now += 1.1
    s.send("SET_HEAD", epoch=0, **hold)
    s.vb.trigger_fall(1)
    s.vb.take_sent()
    assert s.vb.head_until is None and s.vb.epoch == 1
    assert events(s.send("SET_HEAD", epoch=1, **hold)) == [refused(M.SET_HEAD, R.FALLEN)]
    assert events(s.send("SET_POSTURE", epoch=1, posture=P.Posture.REST)) == [refused(M.SET_POSTURE, R.FALLEN)]
    assert s.send("SET_POSTURE", epoch=1, posture=P.Posture.LIMP) == []  # LIMP ends the reflex
    assert not s.vb.fallen and s.vb.posture == "LIMP"
    s.now += 1.1
    s.vb.batt_level = P.BatteryLevel.LOW
    assert events(s.send("SET_HEAD", epoch=1, **hold)) == [refused(M.SET_HEAD, R.LOW_BATT)]


def test_contract_e_queries_reply_only_never_deduped():
    s = Sync()
    for _ in range(2):
        out = s.send("PING", seq=5, token=0x1234)
        assert [t for t, _ in out] == [P.MsgId.PONG] and out[0][1].token == 0x1234
    (t, h), = s.send("HELLO_REQ")
    assert t == P.MsgId.HELLO and (h.proto_major, h.proto_minor) == (P.PROTO_MAJOR, P.PROTO_MINOR)
    assert (h.pose_depth, h.joint_count, h.max_payload) == (P.POSE_DEPTH, P.JOINT_COUNT, P.MAX_PAYLOAD)
    assert [t for t, _ in s.send("STATS_REQ")] == [P.MsgId.STATS]
    assert [t for t, _ in s.send("PCA_READ")] == [P.MsgId.PCA_COUNTS]
    assert s.send("CAL_GET")[0][1].offset == [0] * 16
    pv = s.send("PARAM_GET", id=P.ParamId.WD_REST_MS)[0][1]
    assert (pv.value, pv.default) == (1500, 1500)
    assert acks(s.send("PARAM_GET", id=len(P.PARAMS))) == [(P.MsgId.PARAM_GET, S.BAD_ARG)]
    d = s.send("EEPROM_READ", addr=1000, len=24)[0][1]
    assert d.addr == 1000 and d.data == b"\xff" * 24
    for addr, n in ((1001, 24), (0, 0), (0, 57)):
        assert acks(s.send("EEPROM_READ", addr=addr, len=n)) == [(P.MsgId.EEPROM_READ, S.BAD_ARG)]


def test_contract_f_commands_and_dedup():
    s = Sync(save_busy_s=0.2)
    M = P.MsgId
    assert acks(s.send("SET_STREAM", telem_div=0, joints_div=0, imu_raw_div=0)) == [(M.SET_STREAM, S.OK)]
    assert acks(s.send("CAL_SET", joint=16, offset_a16=0)) == [(M.CAL_SET, S.BAD_ARG)]
    assert acks(s.send("CAL_SET", joint=8, offset_a16=401)) == [(M.CAL_SET, S.BAD_ARG)]
    assert acks(s.send("CAL_SET", seq=40, joint=8, offset_a16=-32)) == [(M.CAL_SET, S.OK)]
    # de-dup: same (seq, type) within 500 ms is re-acked, not executed again
    s.vb.cal[8] = 0
    assert acks(s.send("CAL_SET", seq=40, joint=8, offset_a16=-32)) == [(M.CAL_SET, S.OK)]
    assert s.vb.cal[8] == 0
    s.now += 0.6  # ...but not after the window
    assert acks(s.send("CAL_SET", seq=40, joint=8, offset_a16=-32)) == [(M.CAL_SET, S.OK)]
    assert s.vb.cal[8] == -32
    out = s.send("CAL_SAVE")
    assert acks(out) == [(M.CAL_SAVE, S.OK)] and events(out) == []
    assert acks(s.send("CAL_SAVE")) == [(M.CAL_SAVE, S.EEPROM_BUSY)]
    assert acks(s.send("CAL_SET", joint=8, offset_a16=0)) == [(M.CAL_SET, S.EEPROM_BUSY)]
    assert acks(s.send("CAL_SET", joint=99, offset_a16=0)) == [(M.CAL_SET, S.BAD_ARG)]  # BAD_ARG first
    assert acks(s.send("CAL_REVERT")) == [(M.CAL_REVERT, S.EEPROM_BUSY)]
    assert acks(s.send("IMU_OFFSETS_SET", save=2)) == [(M.IMU_OFFSETS_SET, S.BAD_ARG)]
    assert acks(s.send("IMU_OFFSETS_SET", save=0)) == [(M.IMU_OFFSETS_SET, S.EEPROM_BUSY)]
    assert acks(s.send("PARAM_SET", id=0, value=600, persist=1)) == [(M.PARAM_SET, S.EEPROM_BUSY)]
    assert acks(s.send("PARAM_SET", id=0, value=600, persist=0)) == [(M.PARAM_SET, S.OK)]
    s.now += 0.25
    out = s.send("CAL_REVERT")
    assert events(out) == [(EV.EEPROM_SAVED, 0)] and acks(out) == [(M.CAL_REVERT, S.OK)]
    assert acks(s.send("PARAM_SET", id=0, value=99, persist=0)) == [(M.PARAM_SET, S.BAD_ARG)]
    assert acks(s.send("PARAM_SET", id=99, value=0, persist=0)) == [(M.PARAM_SET, S.BAD_ARG)]
    assert acks(s.send("PARAM_SET", id=0, value=600, persist=2)) == [(M.PARAM_SET, S.BAD_ARG)]
    assert acks(s.send("PARAM_SET", id=0, value=700, persist=1)) == [(M.PARAM_SET, S.OK)]
    # the trick store's commands of protocol 2 (0x20..0x24) are gone: UNKNOWN_TYPE
    for typ in range(0x20, 0x25):
        assert acks(s.raw(typ, b"\x00")) == [(typ, S.UNKNOWN_TYPE)], typ
    assert acks(s.send("REBOOT", magic=1)) == [(M.REBOOT, S.BAD_ARG)]
    s.vb.epoch = 7
    out = s.send("REBOOT", magic=P.REBOOT_MAGIC)
    assert [t for t, _ in out] == [M.ACK, M.HELLO, M.EVENT]
    assert out[1][1].reset_cause == P.ResetCause.REQUESTED and out[1][1].epoch == 8  # boot epoch: the last + 1
    assert events(out) == [(EV.BOOT, P.ResetCause.REQUESTED)]
    assert s.vb.posture == "LIMP" and not s.vb.wd_armed and s.vb.last_cmd is None


def test_contract_g_watchdog_stages_and_params():
    s = Sync()
    s.send("SET_POSTURE", epoch=0, posture=P.Posture.STAND)
    t0 = s.now
    s.vb._tick(t0 + 0.49)
    assert s.vb.wd_stage == 0
    s.vb._tick(t0 + 0.5)
    assert s.vb.wd_stage == 1 and s.vb.mode == P.Mode.LINK_LOST and s.vb.epoch == 1
    s.vb._tick(t0 + 1.5)
    assert s.vb.wd_stage == 2 and s.vb.posture == "REST"
    s.vb._tick(t0 + 12.49)  # the 1 s REST move counts before the 10 s LIMP timer
    assert s.vb.wd_stage == 2 and s.vb.posture == "REST"
    s.vb._tick(t0 + 12.5)  # 12.5 s, as measured on Kilo
    assert s.vb.wd_stage == 3 and s.vb.posture == "LIMP"
    # already limp stays limp; WD_STOP_MS is live
    s2 = Sync()
    s2.send("PARAM_SET", id=P.ParamId.WD_STOP_MS, value=1000, persist=0)
    s2.vb._tick(s2.now + 0.6)
    assert s2.vb.wd_stage == 0
    s2.vb._tick(s2.now + 1.0)
    s2.vb._tick(s2.now + 1.5)
    assert s2.vb.wd_stage == 2 and s2.vb.posture == "LIMP"


def test_contract_h_boot_and_telemetry_divider():
    vb = VirtualBody(None, reset_cause=P.ResetCause.FLASHED)
    vb._boot()
    out = [(t, P.decode_payload(t, p)) for t, _, p in vb.take_sent()]
    assert [t for t, _ in out] == [P.MsgId.HELLO, P.MsgId.EVENT]
    assert out[0][1].reset_cause == P.ResetCause.FLASHED and events(out) == [(EV.BOOT, P.ResetCause.FLASHED)]
    for i in range(10):
        vb._tick(100.0 + i * 0.02)
    tel = [t for t, _, _ in vb.take_sent() if t == P.MsgId.TELEMETRY]
    assert len(tel) == 10 // P.PARAMS[P.ParamId.TELEM_DIV].default


def _telemetry(vb):
    vb._send_telemetry(100.0)
    return [P.decode_payload(t, p) for t, _, p in vb.take_sent() if t == P.MsgId.TELEMETRY][-1]


def test_balance_acts_standing_and_sitting_not_lying():
    s = Sync()
    F = P.TelemetryFlags.BALANCE_ACTIVE
    s.send("SET_POSTURE", epoch=0, posture=P.Posture.STAND)
    assert not _telemetry(s.vb).flags & F
    s.send("SET_BALANCE", enable=1, kp_q8=192, kd_ms=50, deadband_deg=3, max_corr_deg=10)  # no posture flag needed
    assert _telemetry(s.vb).flags & F
    s.send("SET_POSTURE", epoch=0, posture=P.Posture.REST)
    assert not _telemetry(s.vb).flags & F
    s.send("SET_POSTURE", epoch=0, posture=P.Posture.SIT)
    assert _telemetry(s.vb).flags & F
    s.send("SET_BALANCE", enable=0)
    assert not _telemetry(s.vb).flags & F


def test_a_fall_ends_lying_and_limp():
    """1 s FALLEN, LYING (REST, the FELL arg) and LIMP 3 s later: the body does not get up."""
    now = [100.0]
    vb = VirtualBody(None, clock=lambda: now[0])
    vb.process(C.build_frame(P.MsgId.SET_POSTURE, 1, P.SetPosture(epoch=0, posture=P.Posture.STAND).pack()), now[0])
    vb.params[P.ParamId.WD_STOP_MS], vb.params[P.ParamId.WD_REST_MS] = 5000, 10000
    vb.trigger_fall(-1)
    vb.take_sent()
    assert vb.epoch == 1

    def at(t):
        now[0] = 100.0 + t
        vb._tick(now[0])
        return [e for e in events([(t, P.decode_payload(t, p)) for t, _, p in vb.take_sent()])]
    assert at(0.98) == [] and vb.fallen
    assert at(1.02) == [(EV.LYING, -1)] and vb.posture == "REST" and vb.fallen
    at(4.1)
    assert not vb.fallen and vb.posture == "LIMP"
