"""The board on the laptop (kilo.vbody.core): the firmware's own core behind typed calls, with the boot, the line
and the clock CoreBody gives it. What the core does by itself (its reflexes, the watchdog's times, the stream)
is body/test's; here it is seen through the mind's messages."""

from __future__ import annotations

from kilo import calibration as cal
from kilo.protocol import kilo_link_codec as codec
from kilo.protocol import kilo_protocol as P
from kilo.tricks import dynamics as D
from kilo.vbody.core import CORE_BUILD, CoreBody
from kilo.vbody.lockstep import TICK_US

LIMP, STAND = P.Posture.LIMP, P.Posture.STAND
HOLD = 0xFE  # core/posture.h POSTURE_HOLD: the pose a warm boot found


def up(**kw) -> CoreBody:
    """A board that has booted and heard the mind."""
    core = CoreBody(**kw)
    core.step(20)
    core.send(P.Heartbeat())
    return core


def step(core: CoreBody, n: int) -> None:
    """n ticks of a mind that is alive."""
    for i in range(n):
        if i % 5 == 0:
            core.send(P.Heartbeat())
        core.step()


def stand(core: CoreBody) -> None:
    core.send(P.SetPosture(epoch=core.state()["epoch"], posture=STAND, transition_ticks=5, flags=0))
    step(core, 10)
    s = core.state()
    assert s["posture"] == STAND and not s["idle_moving"] and -32768 not in s["out"]


def test_a_boot_says_hello_after_its_time_and_then_telemetry():
    core = CoreBody()
    core.step(14)
    assert core.sent == [] and core.state()["tick"] == 0
    core.step(50)
    (_, hello), = core.frames("HELLO")
    assert (hello.reset_cause, hello.fw_build, hello.epoch) == (P.ResetCause.COLD, CORE_BUILD, 0)
    assert [m.arg for _, m in core.events("BOOT")] == [P.ResetCause.COLD]
    assert 24 <= len(core.frames("TELEMETRY")) <= 26  # 25 a second


def test_a_dead_imu_is_said():
    core = up(imu_ok=False)
    core.step(2)
    assert core.events("IMU_FAULT") and core.state()["imu_fault"]


def test_a_failed_sensor_that_works_again_is_started_once_he_is_limp():
    core = up()
    stand(core)
    core.set_imu("none")
    step(core, 20)
    core.set_imu("fresh")
    step(core, 100)
    assert core.state()["imu_fault"]  # up, it is not tried
    core.send(P.SetPosture(epoch=core.state()["epoch"], posture=LIMP, transition_ticks=0, flags=0))
    starts = core.boot_us // TICK_US
    step(core, starts - 1)
    assert core.state()["imu_fault"] and not core.events("IMU_OK")
    step(core, 3)
    assert not core.state()["imu_fault"] and len(core.events("IMU_OK")) == 1


def test_two_boards_are_two():
    a, b = up(), up()
    stand(a)
    assert b.state()["posture"] == LIMP


def test_a_restart_holds_the_pose_and_what_comes_meanwhile_waits():
    core = up()
    stand(core)
    out = core.state()["out"]
    n = len(core.sent)
    core.reset(warm=True)
    assert not core.sent[n:]
    core.send(P.HelloReq())  # while it boots
    core.step(14)
    assert len(core.frames("HELLO")) == 1
    core.step(3)
    hellos = [m for _, m in core.frames("HELLO")]
    assert len(hellos) == 3 and hellos[1].reset_cause == P.ResetCause.WARM_UNEXPECTED and hellos[1].epoch == 1
    assert core.state()["posture"] == HOLD and core.state()["out"] == out


def test_a_silent_mind_is_noticed_and_a_goal_of_before_is_stale():
    core = up()
    stand(core)
    epoch = core.state()["epoch"]
    core.step(30)
    assert core.events("WATCHDOG") and core.state()["epoch"] == epoch + 1
    core.send(P.SetPosture(epoch=epoch, posture=STAND, transition_ticks=0, flags=0))
    core.step()
    assert core.events("GOAL_REFUSED") and core.state()["epoch"] == epoch + 1


def test_the_imu_follows_the_minds_prediction_only_in_a_stream_of_joint_angles():
    core = up(follow_model=True)
    core.send(P.SetBalance(enable=1, **P.BALANCE_DEFAULTS))
    stand(core)
    s = core.state()
    core.send(P.Pose(epoch=s["epoch"], tick=(s["tick"] + 5) & 0xFFFF, flags=0x0F, leg=[30 * 16, 30 * 16, -30 * 16, -30 * 16] * 2,
                     head=[-32768] * 3, pitch=8 * 16, roll=0, support=0xF))
    step(core, 9)
    assert abs(core.frames("TELEMETRY")[-1][1].pitch - 8 * 16) <= 16
    core.script_attitude(3.0, 0.0)  # a script has it from here on
    step(core, 4)
    assert core.frames("TELEMETRY")[-1][1].pitch == 3 * 16


def test_bytes_that_are_no_frame_are_counted_not_obeyed():
    core = up()
    wire = bytearray(codec.encode_message(P.SetPosture(epoch=0, posture=STAND, transition_ticks=0, flags=0), 9))
    wire[4] ^= 0x55
    n = len(core.frames("ACK"))
    core.feed(bytes(wire))
    core.step(2)
    assert len(core.frames("ACK")) == n and core.state()["posture"] == LIMP


def test_the_board_is_the_body_the_dynamics_have():
    """Its servos' zeros are compiled in: the board of this process is built on this process's model."""
    core = up()
    core.send(P.CalGet())
    core.step(5)
    offs = core.frames("CAL_VALUES")[-1][1].offset
    zeros = D.NOMINAL.body.czp
    assert {j: cal.zero_deg(j, offs[j] / 16) for j in cal.JOINT_DIR} == {j: zeros[j] for j in cal.JOINT_DIR}
