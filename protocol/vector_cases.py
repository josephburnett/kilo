"""Test-vector cases for protocol/vectors/*.json (used by gen.py).

Frame vectors are built from field values with the generated Python bindings
and the Python codec, then checked byte for byte against literals where an
independent source exists (hand-worked examples, published COBS examples).
The C tests re-derive every frame independently and must agree.
"""
from __future__ import annotations

import random

# Hand-worked examples.
DOC_WORKED = [
    {"name": "doc_hello_req_seq0", "msg": "HELLO_REQ", "seq": 0, "fields": {},
     "decoded": "01003e2e", "wire": "0201033e2e00"},
    {"name": "doc_set_posture_stand_seq1", "msg": "SET_POSTURE", "seq": 1,
     "fields": {"epoch": 0, "posture": 3, "transition_ticks": 0, "flags": 1},
     "decoded": "100100030001b4f7", "wire": "03100102030401b4f700"},
]

# Published COBS examples (Wikipedia "Consistent Overhead Byte Stuffing"),
# without the trailing delimiter.
_R = bytes(range(1, 256))
COBS_LITERALS = [
    ("00", "0101"),
    ("0000", "010101"),
    ("00110000", "0102110101"),  # leading zero, then 11 00 00
    ("11220033", "0311220233"),
    ("11223344", "0511223344"),
    ("11000000", "0211010101"),
    (_R[:254].hex(), "ff" + _R[:254].hex()),
    (("00" + _R[:254].hex()), "01ff" + _R[:254].hex()),
    (_R[:255].hex(), "ff" + _R[:254].hex() + "02ff"),
    ((_R[1:255] + b"\x00").hex(), "ff" + _R[1:255].hex() + "0101"),
    ((_R[2:255] + b"\x00\x01"), None),  # filled in below
]
COBS_LITERALS[-1] = ((_R[2:255] + b"\x00\x01").hex(), "fe" + _R[2:255].hex() + "0201")


def frame_cases():
    """(name, msg, seq, fields, note)"""
    OFF = -32768
    return [
        # Pi -> body
        ("hello_req_seq7", "HELLO_REQ", 7, {}, ""),
        ("heartbeat", "HEARTBEAT", 42, {}, ""),
        ("heartbeat_seq255", "HEARTBEAT", 255, {}, "seq wrap edge"),
        ("ping", "PING", 3, {"token": 0xBEEF}, ""),
        ("ping_zero_token", "PING", 0, {"token": 0}, "zero payload bytes"),
        ("set_stream_default", "SET_STREAM", 4, {"telem_div": 2, "joints_div": 0, "imu_raw_div": 0}, ""),
        ("stats_req", "STATS_REQ", 5, {}, ""),
        ("pca_read", "PCA_READ", 6, {}, ""),
        ("set_posture_rest_epoch255", "SET_POSTURE", 8,
         {"epoch": 255, "posture": 1, "transition_ticks": 50, "flags": 0}, "epoch byte first"),
        ("pose_walk", "POSE", 9,
         {"epoch": 3, "tick": 51239, "flags": 0, "leg": [48, 304, -32, 304, 60, 244, -80, 304],
          "head": [OFF, OFF, OFF], "pitch": -32, "roll": 128, "support": 0x0B},
         "epoch byte first; four feet, LB lifting, the body planned to roll right"),
        ("pose_zero", "POSE", 10,
         {"epoch": 0, "tick": 0, "flags": 0, "leg": [0, 240, 0, 240, 0, 240, 0, 240],
          "head": [0, 0, 0], "pitch": 0, "roll": 0, "support": 0}, "many zero bytes"),
        ("pose_joints", "POSE", 14,
         {"epoch": 7, "tick": 900, "flags": 0x6F, "leg": [480, 480, -1280, 960, -960, -960, 960, 720],
          "head": [1520, -480, OFF], "pitch": -480, "roll": 32, "support": 0x0E},
         "four joint-mode legs (a paw up), fall-ok, eased; the tail left to IDLE"),
        ("set_head_hold", "SET_HEAD", 11,
         {"epoch": 3, "mode": 1, "pan": -480, "tilt": 160, "tail": 0, "max_speed_dps": 120}, ""),
        ("set_body_pose", "SET_BODY_POSE", 12,
         {"epoch": 3, "pitch": 80, "roll": -48, "dheight_mm": -5, "xshift_mm": 4}, ""),
        ("set_balance", "SET_BALANCE", 13,
         {"enable": 1, "kp_q8": 128, "kd_ms": 20, "deadband_deg": 1, "max_corr_deg": 15}, ""),
        ("set_eyes_left_green", "SET_EYES", 20, {"led_mask": 0x38, "r": 0, "g": 255, "b": 0}, ""),
        ("beep_1", "BEEP", 21, {"notes": [{"note": 12, "dur_10ms": 10}]}, ""),
        ("beep_8_max", "BEEP", 22,
         {"notes": [{"note": n, "dur_10ms": d} for n, d in
                    [(0, 5), (2, 5), (4, 5), (5, 5), (7, 5), (9, 5), (11, 5), (-12, 50)]]}, "max notes"),
        ("cal_get", "CAL_GET", 23, {}, ""),
        ("cal_set", "CAL_SET", 24, {"joint": 8, "offset_a16": -64}, ""),
        ("cal_save", "CAL_SAVE", 25, {}, ""),
        ("cal_revert", "CAL_REVERT", 26, {}, ""),
        ("imu_offsets_set", "IMU_OFFSETS_SET", 27,
         {"accel_x": -1234, "accel_y": 567, "accel_z": 1688, "gyro_x": 12, "gyro_y": -3,
          "gyro_z": 0, "save": 1}, ""),
        ("param_get", "PARAM_GET", 28, {"id": 1}, ""),
        ("param_set_persist", "PARAM_SET", 29, {"id": 5, "value": -300, "persist": 1}, ""),
        ("eeprom_read", "EEPROM_READ", 30, {"addr": 0, "len": 56}, ""),
        ("reboot", "REBOOT", 31, {"magic": 0x4B49}, ""),
        # Body -> Pi
        ("hello_boot", "HELLO", 0,
         {"proto_major": 3, "proto_minor": 0, "fw_build": 0xDEADBEEF, "reset_cause": 1,
          "last_alive_tick": 0, "caps": 0x1D, "max_payload": 60, "pose_depth": 5,
          "joint_count": 11, "config_state": 0, "epoch": 0}, "unsolicited on boot"),
        ("telemetry", "TELEMETRY", 1,
         {"tick": 51234, "pitch": -35, "roll": 12, "rate_pitch": 160, "rate_roll": -16,
          "rate_yaw": 0, "dist_mm": 312, "batt_mv": 7820, "mode": 3, "owners": 0x11,
          "flags": 0x08AD, "last_rx_seq": 22, "limited": 0x04, "ref_pitch": -32, "ref_roll": 128,
          "corr_pitch": 4, "corr_roll": -16, "pose_queued": 3, "support": 0x0B,
          "tick_load": 47, "rx_err": 0, "epoch": 3}, ""),
        ("joints", "JOINTS", 2,
         {"tick": 100, "angle": [0, -160, 480, 720, 720, -720, -720, 160, 160, -160, -1440]}, ""),
        ("imu_raw", "IMU_RAW", 3,
         {"tick": 101, "accel_x": 120, "accel_y": -340, "accel_z": 16384, "gyro_x": -5,
          "gyro_y": 3, "gyro_z": 0}, ""),
        ("battery_raw", "BATTERY_RAW", 3, {"tick": 102, "pack_counts": 765, "supply_counts": 226}, ""),
        ("ack_ok", "ACK", 4, {"seq": 30, "type": 0x3F, "status": 0}, ""),
        ("ack_bad_arg_param_set", "ACK", 5, {"seq": 18, "type": 0x3E, "status": 2}, ""),
        ("event_fell", "EVENT", 6, {"code": 2, "arg": -1, "tick": 4000, "epoch": 4}, ""),
        ("event_goal_refused", "EVENT", 7,
         {"code": 13, "arg": (0x11 << 8) | 10, "tick": 4100, "epoch": 4}, "POSE refused STALE"),
        ("event_goal_refused_uncalibrated", "EVENT", 17,
         {"code": 13, "arg": (0x10 << 8) | 11, "tick": 4200, "epoch": 0}, "STAND refused: config DEFAULTED"),
        ("event_ir_key_repeat", "EVENT", 50, {"code": 18, "arg": 0x100 | 0x18, "tick": 4300, "epoch": 4},
         "IR remote key 2 held (NEC command 0x18 | repeat)"),
        ("ack_eeprom_busy", "ACK", 18, {"seq": 25, "type": 0x3A, "status": 9}, "CAL_SAVE while a save runs"),
        ("cal_values_zero", "CAL_VALUES", 8, {"offset": [0] * 16}, "32 zero bytes: COBS stress"),
        ("cal_values", "CAL_VALUES", 9,
         {"offset": [16, -32, 0, 0, 0, 0, 0, 0, 48, -48, 64, -64, 80, -80, 96, -96]}, ""),
        ("param_value", "PARAM_VALUE", 10,
         {"id": 0, "value": 500, "min": 100, "max": 5000, "default": 500}, ""),
        ("eeprom_data_1", "EEPROM_DATA", 11, {"addr": 704, "data": "a5"}, "min variable length"),
        ("eeprom_data_56_zero", "EEPROM_DATA", 12, {"addr": 0, "data": "00" * 56},
         "58 B payload of mostly 0x00: COBS stress"),
        ("pong", "PONG", 13, {"token": 0xBEEF, "tick": 777}, ""),
        ("stats", "STATS", 14,
         {"uptime_s": 86400, "overruns": 0, "max_tick_us": 9876, "stack_free_min": 212,
          "rx_crc_err": 1, "rx_overflow": 0, "i2c_err": 2, "imu_stale": 0, "dmp_rate_hz": 100,
          "pose_dropped": 3, "pose_underruns": 1}, ""),
        ("pca_counts", "PCA_COUNTS", 15,
         {"counts": [0x1000, 0x1000, 0x1000, 0, 0, 0, 0, 0, 307, 300, 290, 310, 205, 410, 205, 410]},
         "full-off bit"),
        ("log_max", "LOG", 16,
         {"text": b"kilo: 60 byte log line ........................ end|".ljust(60, b"!").hex()},
         "max payload 60 B"),
    ]


def build(P, C):
    frames = []
    for name, msg, seq, fields, note in [(d["name"], d["msg"], d["seq"], d["fields"], "doc worked example")
                                         for d in DOC_WORKED] + frame_cases():
        cls = _cls(P, msg)
        obj = P.from_dict(cls, fields)
        payload = obj.pack()
        dec = C.build_decoded(cls.ID, seq, payload)
        wire = C.build_frame(cls.ID, seq, payload)
        frames.append({
            "name": name, "msg": msg, "type": cls.ID, "dir": cls.DIR.value,
            "kind": cls.KIND.value, "seq": seq, "fields": P.to_dict(obj),
            "payload": payload.hex(), "decoded": dec.hex(), "wire": wire.hex(),
            "note": note,
        })
    for d in DOC_WORKED:
        f = next(x for x in frames if x["name"] == d["name"])
        if (f["decoded"], f["wire"]) != (d["decoded"], d["wire"]):
            raise AssertionError(f"worked example {d['name']} mismatch: {f['decoded']} {f['wire']}")
    assert len(frames) >= 30
    for m in P.MESSAGES.values():
        assert any(f["type"] == m.ID for f in frames), f"no vector for {m.NAME}"

    def wire_of(t, s, payload):
        return C.build_frame(t, s, bytes.fromhex(payload) if isinstance(payload, str) else payload).hex()

    def raw_frame(body: bytes, crc_xor: int = 0) -> str:
        c = C.crc16(body) ^ crc_xor
        return (C.cobs_encode(body + bytes([c & 0xFF, c >> 8])) + b"\x00").hex()

    ping = bytes.fromhex(next(f for f in frames if f["name"] == "ping")["decoded"])
    bp = next(f for f in frames if f["name"] == "beep_8_max")
    errors = [
        {"name": "crc_flipped", "wire": raw_frame(bytes([0x03, 0x03, 0xEF, 0xBE]), 0x0001),
         "error": "bad_crc"},
        {"name": "payload_bit_flipped", "wire": (C.cobs_encode(ping[:2] + bytes([ping[2] ^ 0x10]) + ping[3:]) + b"\x00").hex(),
         "error": "bad_crc"},
        {"name": "doc_example_crc_swapped", "wire": "0201032e3e00", "error": "bad_crc"},
        {"name": "cobs_code_past_end", "wire": "0501020300", "error": "bad_cobs"},
        {"name": "cobs_last_block_short", "wire": "0201033e00", "error": "bad_cobs"},
        {"name": "cobs_zero_inside", "wire": "0301000200", "error": "bad_cobs"},
        {"name": "cobs_empty", "wire": "00", "error": "bad_cobs"},
        {"name": "decoded_too_short", "wire": (C.cobs_encode(bytes([0x02, 0x00, 0x00])) + b"\x00").hex(),
         "error": "bad_length"},
        {"name": "encoded_too_long", "wire": (C.cobs_encode(bytes([0x8F, 0x00]) + b"x" * 61 + b"\x00\x00") + b"\x00").hex(),
         "error": "bad_length"},
        {"name": "ping_payload_too_long", "wire": wire_of(0x03, 9, "efbe00"), "error": "bad_length",
         "type": 0x03, "seq": 9},
        {"name": "heartbeat_with_payload", "wire": wire_of(0x02, 10, "00"), "error": "bad_length",
         "type": 0x02, "seq": 10},
        {"name": "beep_count_mismatch",
         "wire": wire_of(0x31, 11, "07" + bp["payload"][2:]), "error": "bad_length", "type": 0x31, "seq": 11},
        {"name": "beep_zero_notes", "wire": wire_of(0x31, 12, "00"), "error": "bad_length",
         "type": 0x31, "seq": 12},
        {"name": "eeprom_data_empty", "wire": wire_of(0x88, 13, "c002"), "error": "bad_length",
         "type": 0x88, "seq": 13},
        {"name": "telemetry_short", "wire": wire_of(0x81, 14, "00" * 25), "error": "bad_length",
         "type": 0x81, "seq": 14},
        {"name": "unknown_pi_type", "wire": wire_of(0x7D, 15, ""), "error": "unknown_type",
         "type": 0x7D, "seq": 15},
        {"name": "unknown_body_type", "wire": wire_of(0x90, 16, "0102"), "error": "unknown_type",
         "type": 0x90, "seq": 16},
        {"name": "type_zero", "wire": wire_of(0x00, 17, ""), "error": "unknown_type",
         "type": 0x00, "seq": 17},
    ]
    for e in errors:
        try:
            C.parse_frame(bytes.fromhex(e["wire"]))
        except C.FrameError as ex:
            if ex.kind != e["error"]:
                raise AssertionError(f"{e['name']}: got {ex.kind}, want {e['error']}")
        else:
            raise AssertionError(f"{e['name']}: parsed OK")

    # Streams: concatenated bytes and the expected sequence of results.
    w = {f["name"]: f["wire"] for f in frames}
    streams = [
        {"name": "back_to_back_with_resync_zeros",
         "bytes": "0000" + w["doc_hello_req_seq0"] + w["ping"] + "00" + w["telemetry"],
         "expect": [{"ok": 0x01, "seq": 0}, {"ok": 0x03, "seq": 3}, {"ok": 0x81, "seq": 1}]},
        {"name": "dropped_byte_damages_one_frame",
         "bytes": w["ping"][:4] + w["ping"][6:] + w["set_head_hold"],
         "expect": [{"error": "bad_crc"}, {"ok": 0x12, "seq": 11}]},
        {"name": "garbage_then_frame",
         "bytes": "ffffff00" + w["heartbeat"],
         "expect": [{"error": "bad_cobs"}, {"ok": 0x02, "seq": 42}]},
        {"name": "overflow_then_frame",
         "bytes": "01" * 70 + "00" + w["pong"],
         "expect": [{"error": "overflow"}, {"ok": 0x89, "seq": 13}]},
    ]
    for s in streams:
        got = []
        for r in C.StreamDecoder().feed(bytes.fromhex(s["bytes"])):
            got.append({"error": r.kind} if isinstance(r, C.FrameError) else {"ok": r.type, "seq": r.seq})
        if got != s["expect"]:
            raise AssertionError(f"stream {s['name']}: {got}")

    frames_doc = {
        "comment": "GENERATED by protocol/gen.py (cases in protocol/vector_cases.py). "
                   "wire includes the trailing 0x00. error kinds: bad_cobs, bad_crc, "
                   "bad_length, unknown_type, overflow (streams only). For bad_length on a "
                   "CRC-valid frame and unknown_type, type/seq are trustworthy.",
        "crc_check": {"input_ascii": "123456789", "crc": 0x29B1},
        "frames": frames,
        "errors": errors,
        "streams": streams,
    }

    cobs = []
    for data, enc in COBS_LITERALS:
        got = C.cobs_encode(bytes.fromhex(data)).hex()
        if got != enc:
            raise AssertionError(f"COBS literal mismatch for {data[:16]}...: {got[:32]}")
        cobs.append({"data": data, "encoded": enc, "source": "published example"})
    rng = random.Random(1234)
    for n in (0, 1, 2, 64, 253, 254, 255, 300, 508, 509, 600):
        data = bytes(rng.choice([0, 0, rng.randrange(1, 256)]) if rng.random() < 0.1 else rng.randrange(1, 256)
                     for _ in range(n))
        cobs.append({"data": data.hex(), "encoded": C.cobs_encode(data).hex(), "source": f"random n={n}"})
    for n in (508, 509, 762):
        data = bytes((i % 255) + 1 for i in range(n))
        cobs.append({"data": data.hex(), "encoded": C.cobs_encode(data).hex(), "source": f"nonzero run n={n}"})
    for c in cobs:
        assert C.cobs_decode(bytes.fromhex(c["encoded"])) == bytes.fromhex(c["data"]) or c["data"] == ""
    cobs_doc = {"comment": "GENERATED by protocol/gen.py. encoded excludes the 0x00 delimiter.",
                "vectors": cobs}
    return frames_doc, cobs_doc


def _cls(P, msg):
    return P.MESSAGES[P.MsgId[msg].value]


def host_frame_cases():
    """The laptop channel (spec [host_messages]): (name, msg, seq, fields, note).
    Every host message at least once; nested payloads as dicts."""
    tel = {"tick": 51234, "pitch": -35, "roll": 12, "batt_mv": 7820, "mode": 2, "flags": 0x0084, "epoch": 3}
    hello = {"proto_major": 2, "proto_minor": 0, "fw_build": 0x45524F43, "reset_cause": 0,
             "max_payload": 60, "joint_count": 11, "epoch": 3}
    link = {"frames_rx": 1200, "frames_tx": 340, "bytes_rx": 52000, "bytes_tx": 4100, "heartbeats": 30}
    event = {"code": 13, "arg": 0x100A, "tick": 51000, "epoch": 3}
    return [
        ("status_req", "STATUS_REQ", 0, {}, ""),
        ("control_take_keepalive", "CONTROL", 1, {"take": 1, "keepalive": 1}, ""),
        ("keepalive", "KEEPALIVE", 2, {}, ""),
        ("posture_stand", "POSTURE", 3, {"posture": 3, "transition_ticks": 0, "flags": 0}, ""),
        ("param_get", "PARAM_GET", 4, {"id": 5}, ""),
        ("param_set", "PARAM_SET", 5, {"id": 5, "value": -300, "persist": 1}, ""),
        ("reboot", "REBOOT", 13, {}, ""),
        ("telem_sub_10hz", "TELEM_SUB", 6, {"hz": 10}, ""),
        ("log_sub_tail", "LOG_SUB", 7, {"enable": 1, "tail": 20, "min_level": 1}, ""),
        ("result_ok", "RESULT", 3, {"request": 0x10, "code": 0, "text": ""}, "empty tail"),
        ("result_not_controller", "RESULT", 5, {"request": 0x12, "code": 2, "text": b"no control".hex()}, ""),
        ("status", "STATUS", 0,
         {"host_version": 1, "mind_build": 0x1E1405F0, "uptime_ms": 123456, "state": 0x1F, "controller": 1,
          "clients": 2, "proto_ok": 1, "telemetry_age_ms": 12, "reboots": 0, "telemetry_count": 3086,
          "event_count": 2, "last_event": event, "hello": hello, "link": link, "telemetry": tel},
         "nested HELLO, EVENT, TELEMETRY and link stats"),
        ("telem", "TELEM", 0,
         {"uptime_ms": 99, "state": 0x0B, "telemetry_age_ms": 0xFFFF, "telemetry_count": 0, "event_count": 0,
          "last_event": {}, "link": {}, "telemetry": {}}, "no telemetry yet: zeros"),
        ("log_line", "LOG_LINE", 0,
         {"seq": 41, "t_ms": 2500, "level": 1, "text": b"link connected".hex()}, ""),
        ("log_line_max", "LOG_LINE", 0,
         {"seq": 0xFFFFFFFF, "t_ms": 1, "level": 3, "text": (b"x" * 159).hex()}, "max text"),
        ("flash_begin_persist", "FLASH_BEGIN", 11,
         {"build": 0x3D441EC0, "image_size": 31234, "crc32": 0xCBF43926, "flags": 1}, "PERSIST"),
        ("flash_data_first", "FLASH_DATA", 0, {"offset": 0, "data": "0c945c00" + "0c946e00" * 49},
         "max chunk: the first 200 B of an AVR vector table"),
        ("flash_data_last", "FLASH_DATA", 0, {"offset": 31200, "data": "ff" * 34}, "the tail, 34 B"),
        ("flash_commit", "FLASH_COMMIT", 12, {}, ""),
        ("flash_status_programming", "FLASH_STATUS", 0,
         {"phase": 4, "error": 0, "attempt": 1, "stk_cmd": 0, "page": 17, "pages": 245, "received": 31234,
          "build": 0x3D441EC0, "fw_build": 0, "reset_cause": 0}, "page 17 of 245"),
        ("flash_status_done", "FLASH_STATUS", 0,
         {"phase": 7, "error": 0, "attempt": 1, "stk_cmd": 0, "page": 245, "pages": 245, "received": 31234,
          "build": 0x3D441EC0, "fw_build": 0x3D441EC0, "reset_cause": 1}, "DONE: HELLO FLASHED with the build"),
        ("flash_status_sync_timeout", "FLASH_STATUS", 0,
         {"phase": 8, "error": 6, "attempt": 2, "stk_cmd": 0x30, "page": 0, "pages": 245, "received": 31234,
          "build": 0x3D441EC0, "fw_build": 0, "reset_cause": 0}, "FAILED SYNC_TIMEOUT on GET_SYNC"),
        ("update_begin", "UPDATE_BEGIN", 14, {"image_size": 524288, "crc32": 0xCBF43926, "flags": 0}, "512 KB, checked"),
        ("update_begin_force", "UPDATE_BEGIN", 15, {"image_size": 4194304, "crc32": 0x1C291CA3, "flags": 1},
         "FORCE, the largest image"),
        ("update_data_first", "UPDATE_DATA", 0, {"offset": 0, "data": "0c0000ea" * 50},
         "max chunk: an ARM branch, repeated"),
        ("update_data_last", "UPDATE_DATA", 0, {"offset": 524200, "data": "00" * 88}, "the tail, 88 B"),
        ("update_commit", "UPDATE_COMMIT", 16, {}, ""),
        ("update_status_writing", "UPDATE_STATUS", 0,
         {"phase": 3, "error": 0, "received": 524288, "image_size": 524288, "done": 65536, "crc32": 0xCBF43926,
          "card_crc32": 0}, "64 KB of 512 KB written"),
        ("update_status_done", "UPDATE_STATUS", 0,
         {"phase": 6, "error": 0, "received": 524288, "image_size": 524288, "done": 524288, "crc32": 0xCBF43926,
          "card_crc32": 0xCBF43926}, "DONE: read back, installed"),
        ("update_status_not_a_kernel", "UPDATE_STATUS", 0,
         {"phase": 7, "error": 5, "received": 1000, "image_size": 1000, "done": 0, "crc32": 0x12345678,
          "card_crc32": 0}, "FAILED: no marker"),
        ("walk_list_first", "WALK_LIST", 17, {"after": 0}, "from the oldest walk kept"),
        ("walk_list_next", "WALK_LIST", 18, {"after": 3}, "the walk after id 3"),
        ("walk_info_found", "WALK_INFO", 17,
         {"found": 1, "kept": 2, "recording": 0, "capacity": 6291456, "used": 145000, "dropped_walks": 0,
          "dropped_records": 0, "id": 1, "start_ms": 12345, "duration_ms": 8040, "bytes": 72000, "records": 1900,
          "feet": 380, "flags": 0b1010,
          "text": b"gait=trot dir=forward speed=55.6 end=stopped".hex()}, "a whole walk, ended as asked, streamed"),
        ("walk_info_none", "WALK_INFO", 18,
         {"found": 0, "kept": 2, "recording": 3, "capacity": 6291456, "used": 145000, "dropped_walks": 0,
          "dropped_records": 0, "id": 0, "start_ms": 0, "duration_ms": 0, "bytes": 0, "records": 0, "feet": 0,
          "flags": 0, "text": ""}, "no walk after 3 (3 is being recorded)"),
        ("walk_fetch", "WALK_FETCH", 19, {"id": 1, "offset": 0}, "walk 1 from its start"),
        ("walk_fetch_stop", "WALK_FETCH", 20, {"id": 0, "offset": 0}, "stop this client's fetch"),
        ("walk_data", "WALK_DATA", 0, {"id": 1, "offset": 400, "total": 72000, "status": 0, "data": "05" * 200},
         "a full chunk"),
        ("walk_data_end", "WALK_DATA", 0, {"id": 1, "offset": 72000, "total": 72000, "status": 1, "data": ""},
         "the end"),
        ("rec_status_req", "REC_STATUS_REQ", 21, {}, "the flight recorder's state"),
        ("rec_status", "REC_STATUS", 21,
         {"clock_ms": 900000, "boot": 7, "capacity": 67108864, "used": 3276800, "block_bytes": 16384, "blocks": 200,
          "first_seq": 0, "next_seq": 199, "oldest_ms": 0, "dropped_blocks": 0, "records": 81000, "skipped": 9000,
          "runs": 9, "card_state": 2, "save_on": 1, "saved_seq": 190, "unsaved_bytes": 150000,
          "card_bytes": 3100000, "card_files": 12, "card_boots": 3, "writes": 760, "write_max_us": 41000,
          "slow_writes": 0, "card_errors": 0}, "15 minutes in, saving on, idle"),
        ("rec_fetch_last", "REC_FETCH", 22, {"boot": 0, "from_ms": 300000, "to_ms": 0xFFFFFFFF, "what": 0},
         "this boot's last 10 minutes"),
        ("rec_fetch_log", "REC_FETCH", 23, {"boot": 6, "from_ms": 0, "to_ms": 0xFFFFFFFF, "what": 1},
         "boot 6's saved log"),
        ("metrics_req", "METRICS_REQ", 24, {"index": 0}, "the first metrics line"),
        ("metrics", "METRICS", 24, {"index": 0, "count": 6, "text": b"keys: total=12 acted=9 ignored=2 refused=1".hex()},
         "one line of 6"),
        ("rec_bench", "REC_BENCH", 25, {"count": 32}, "32 writes of each size"),
        ("bench_result", "BENCH_RESULT", 0,
         {"write_bytes": 4096, "count": 32, "error": 0, "min_us": 900, "mean_us": 1500, "max_us": 12000,
          "sync_us": 3000, "close_us": 0, "remove_us": 0}, "32 writes of 4 KiB"),
        ("bench_result_end", "BENCH_RESULT", 0,
         {"write_bytes": 0, "count": 0, "error": 0, "min_us": 0, "mean_us": 0, "max_us": 0,
          "sync_us": 0, "close_us": 2500, "remove_us": 1800}, "the end: close and delete"),
        ("rec_save_now", "REC_SAVE", 26, {"mode": 2}, "a save now"),
        ("rec_delete_all", "REC_DELETE", 27, {"boot": 0xFFFFFFFF}, "every earlier boot's recordings"),
        ("maintenance_on", "MAINTENANCE", 27, {"mode": 1}, "maintenance on"),
        ("maintenance_status", "MAINTENANCE_STATUS", 27, {"on": 1, "limp": 0, "mover": 6, "for_s": 2},
         "in maintenance, on his way down"),
        ("guard_off", "GUARD", 28, {"mode": 0}, "the distance guard off"),
        ("guard_status", "GUARD_STATUS", 28,
         {"enabled": 1, "zone": 1, "action": 3, "eyes": 1, "eyes_driven": 1, "dist_mm": 287, "raw_mm": 291,
          "blue_mm": 316, "red_mm": 150, "speed_mm_s": 180, "zone_changes": 4, "stops": 1, "pullbacks": 0,
          "refused": 2}, "holding after a stop at BLUE"),
        ("guard_status_tired", "GUARD_STATUS", 28,
         {"enabled": 1, "zone": 0, "action": 0, "eyes": 3, "eyes_driven": 1, "dist_mm": 0, "raw_mm": 0,
          "blue_mm": 200, "red_mm": 150, "speed_mm_s": 0, "zone_changes": 6, "stops": 1, "pullbacks": 1,
          "refused": 0}, "clear, the eyes orange: low battery"),
        ("cal_set", "CAL", 29, {"op": 1, "joint": 10, "offset_a16": 136}, "joint 10 (right hind shoulder) to +8.5 deg"),
        ("cal_status", "CAL_STATUS", 29,
         {"op": 1, "saved": 0, "offset": [0, 0, 0, 0, 0, 0, 0, 0, 32, -48, 136, 32, 16, 0, -16, 8]},
         "the offsets after the SET"),
        ("param_value", "PARAM_VALUE", 4, {"id": 5, "value": 160, "min": 16, "max": 800, "default": 160},
         "SLEW_MAX_A16 at its default"),
        ("sound_play", "SOUND", 30, {"op": 1, "volume": 0, "name": b"meow".hex()}, "play a meow (one of the family)"),
        ("sound_status", "SOUND_STATUS", 30,
         {"result": 1, "enabled": 1, "volume": 70, "sounds": 7, "state": 2, "played": 12, "requests": 15,
          "unknown": 1, "dropped": 2, "late": 0, "callback_max_us": 38, "last": b"meow2".hex()},
         "queued while meow2 plays"),
        ("sound_list", "SOUND_LIST", 31, {"index": 0}, "the first sound in the image"),
        ("sound_info", "SOUND_INFO", 31, {"index": 0, "count": 7, "rate": 22050, "samples": 20948,
                                          "name": b"hiss".hex()}, "hiss, 0.95 s"),
        ("trick", "TRICK", 32, {"name": b"push_up".hex()}, "push-ups (the model calls them risky: only from here)"),
        ("camera_req", "CAMERA_REQ", 33, {}, "how the camera stands"),
        ("camera_status", "CAMERA_STATUS", 33,
         {"now": {"state": 2, "error": 0, "sensor": 0x5647, "format": 1, "fps": 15, "width": 640, "height": 480},
          "clock_ms": 70000, "seq": 1000, "frame_ms": 69980, "first_ms": 3300, "frames": 998, "dropped": 1,
          "short_frames": 1, "rx_errors": 0, "rx_status": 0xC000, "interrupts": 5000, "isr_max_us": 9,
          "hold_max_us": 400}, "capturing"),
        ("camera_fetch", "CAMERA_FETCH", 34, {"after": 1000}, "the next frame after 1000"),
        ("camera_frame", "CAMERA_FRAME", 34,
         {"result": 0, "format": 1, "width": 640, "height": 480, "seq": 1002, "t_us_lo": 70113000, "t_us_hi": 0,
          "bytes": 384000}, "frame 1002 follows"),
        ("camera_frame_not_yet", "CAMERA_FRAME", 35,
         {"result": 1, "format": 0, "width": 0, "height": 0, "seq": 0, "t_us_lo": 0, "t_us_hi": 0, "bytes": 0},
         "none newer yet"),
        ("camera_data", "CAMERA_DATA", 0, {"seq": 1002, "offset": 230, "data": "a5" * 230}, "its second chunk"),
    ]


def _host_from_dict(P, cls, d):
    """from_dict for Host* classes: nested dataclass fields from dicts."""
    import dataclasses
    kw = {}
    for f in dataclasses.fields(cls):
        if f.name not in d:
            continue
        v = d[f.name]
        if str(f.type) == "bytes":
            v = bytes.fromhex(v)
        elif isinstance(v, dict):
            v = P.from_dict(getattr(P, str(f.type)), v)
        kw[f.name] = v
    return cls(**kw)


def build_host(P, C):
    frames = []
    for name, msg, seq, fields, note in host_frame_cases():
        cls = P.HOST_MESSAGES[P.HostMsgId[msg].value]
        obj = _host_from_dict(P, cls, fields)
        payload = obj.pack()
        assert cls.unpack(payload) == obj, name
        frames.append({"name": name, "msg": msg, "type": cls.ID, "dir": cls.DIR, "kind": cls.KIND.value,
                       "seq": seq, "fields": P.to_dict(obj), "payload": payload.hex(),
                       "wire": C.build_host_frame(cls.ID, seq, payload).hex(), "note": note})
    for m in P.HOST_MESSAGES.values():
        assert any(f["type"] == m.ID for f in frames), f"no host vector for {m.NAME}"
    # Worked example, by hand: STATUS_REQ seq 0 = len 4, type 01, seq 00, CRC of 01 00 (0x2E3E, as HELLO_REQ).
    assert next(f for f in frames if f["name"] == "status_req")["wire"] == "040001003e2e"
    good = bytes.fromhex(next(f for f in frames if f["name"] == "posture_stand")["wire"])
    errors = [
        {"name": "crc_flipped", "wire": (good[:-1] + bytes([good[-1] ^ 0x01])).hex(), "error": "bad_crc"},
        {"name": "length_too_short", "wire": "0300010000", "error": "bad_length"},
        {"name": "length_too_long", "wire": (P.HOST_MAX_FRAME - 1).to_bytes(2, "little").hex(), "error": "bad_length"},
    ]
    for e in errors:
        try:
            C.HostStreamDecoder().feed(bytes.fromhex(e["wire"]))
        except C.HostFrameError as ex:
            assert ex.kind == e["error"], e["name"]
        else:
            raise AssertionError(f"host {e['name']}: parsed OK")
    # Payload-length / type checks on CRC-good frames (answered with RESULT, not fatal).
    checks = [
        {"name": "posture_short", "wire": C.build_host_frame(0x10, 11, b"\x03\x00").hex(), "status": "bad_len"},
        {"name": "unknown_type", "wire": C.build_host_frame(0x7D, 12, b"").hex(), "status": "unknown_type"},
        {"name": "flash_range_unused", "wire": C.build_host_frame(0x4F, 13, b"").hex(), "status": "unknown_type"},
        {"name": "flash_begin_short", "wire": C.build_host_frame(0x40, 14, b"\x00" * 12).hex(), "status": "bad_len"},
    ]
    for c in checks:
        (f,) = C.HostStreamDecoder().feed(bytes.fromhex(c["wire"]))
        st = P.host_payload_len_status(f.type, f.payload)
        assert st == {"bad_len": P.LEN_BAD, "unknown_type": P.LEN_UNKNOWN_TYPE}[c["status"]], c["name"]
    # The flash image's CRC-32 (FLASH_BEGIN.crc32): zlib's (IEEE 802.3, reflected 0xEDB88320, init and
    # final xor 0xFFFFFFFF). The check value of "123456789", and a longer pattern the mind must agree on.
    import zlib
    pattern = bytes((i * 7 + 3) & 0xFF for i in range(1000))
    crc32 = [{"name": "check", "data": b"123456789".hex(), "crc": f"{zlib.crc32(b'123456789'):08x}"},
             {"name": "empty", "data": "", "crc": f"{zlib.crc32(b''):08x}"},
             {"name": "pattern_1000", "data": pattern.hex(), "crc": f"{zlib.crc32(pattern):08x}"}]
    assert crc32[0]["crc"] == "cbf43926"
    return {
        "comment": "GENERATED by protocol/gen.py (cases in protocol/vector_cases.py). The laptop channel: "
                   "wire = len u16 LE | type | seq | payload | crc16 LE. errors: the stream is out of step "
                   "(close it); checks: a CRC-good frame whose payload length or type is wrong (RESULT "
                   "BAD_LEN / UNKNOWN_TYPE); crc32: the flash image's CRC-32 (zlib.crc32).",
        "frames": frames,
        "errors": errors,
        "checks": checks,
        "crc32": crc32,
    }
