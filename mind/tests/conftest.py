"""Test plumbing: the frozen model, and a scripted peer (body end) on a loopback transport, speaking
the real codec (COBS + CRC) and the generated message layouts.

The Python tests run on the frozen model (protocol/frozen_model.toml, installed here before anything
reads the model): they test the code's properties on a body that does not change as Kilo learns his
own. What Kilo needs of the live model is tested in kernel/host/tests/test_requirements.cpp.
The mind's own code they call is a library (kilo.core), brought up to date here, once a run.
"""

from __future__ import annotations

import importlib.util
import os
from pathlib import Path


def _install_frozen_model() -> None:
    spec = importlib.util.spec_from_file_location("kilo_frozen_model",
                                                  Path(__file__).resolve().parents[2] / "protocol" / "frozen.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.install()


_install_frozen_model()

from kilo import core  # noqa: E402

if os.environ.get(core.BUILT) != str(core.HOST):  # once a run: the workers (-n) and every subprocess a test starts are told
    core.build()
    os.environ[core.BUILT] = str(core.HOST)

import threading  # noqa: E402
import time  # noqa: E402
from typing import Any, Callable  # noqa: E402

import pytest  # noqa: E402

from kilo.link.codec import DecodeError, Frame, KiloCodec  # noqa: E402
from kilo.protocol import kilo_protocol as P  # noqa: E402
from kilo.link.messages import KiloMessages  # noqa: E402
from kilo.link.serial_link import LinkConfig, SerialLink  # noqa: E402
from kilo.link.transport import loopback_pair  # noqa: E402
from kilo.stepclock import StepClock  # noqa: E402


class Peer:
    """Scripted body end: records frames, optional handler answers them."""

    def __init__(self, end: Any, codec: Any = None, msgs: Any = None, clock: Callable[[], float] = time.monotonic):
        self.end = end
        self.clock = clock  # frames are stamped with it (a StepClock in stepped tests)
        self.consumed = 0  # bytes read and handled
        self.codec = codec or KiloCodec()
        self.msgs = msgs or KiloMessages()
        self.dec = self.codec.new_decoder()
        self.frames: list[tuple[float, str, int, bytes]] = []
        self.handler: Callable[["Peer", str, Frame], None] | None = None
        self.seq = 0
        self._run = True
        self._lock = threading.Lock()
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self) -> None:
        while self._run:
            try:
                data = self.end.read(256)
            except OSError:
                time.sleep(0.01)
                continue
            for f in self.dec.feed(data):
                if isinstance(f, DecodeError):
                    continue
                name = self.msgs.name_of(f.type)
                with self._lock:
                    self.frames.append((self.clock(), name, f.seq, f.payload))
                if self.handler:
                    self.handler(self, name, f)
            with self._lock:
                self.consumed += len(data)

    def sync(self, timeout: float = 5.0) -> None:
        """Return once every byte written to this end so far has been handled."""
        written = self.end.rx_written
        end = time.monotonic() + timeout
        while True:
            with self._lock:
                if self.consumed >= written:
                    return
            if time.monotonic() > end:
                raise TimeoutError("peer did not catch up")
            time.sleep(0.0005)

    def send(self, name: str, **fields: Any) -> None:
        payload = self.msgs.pack(name, **fields)
        self.end.write(self.codec.encode(self.msgs.type_of(name), self.seq, payload))
        self.seq = (self.seq + 1) & 0xFF

    def of(self, name: str, since: float = 0.0) -> list[tuple[float, str, int, bytes]]:
        with self._lock:
            return [f for f in self.frames if f[1] == name and f[0] >= since]

    def wait_for(self, pred: Callable[[], bool], timeout: float = 2.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.005)
        return pred()

    def stop(self) -> None:
        self._run = False
        self._t.join(1)

    # convenience senders
    def telemetry(self, tick: int = 1, epoch: int = 0, mode: int = 2, **kw: Any) -> None:
        f = dict(tick=tick, pitch=0, roll=0, rate_pitch=0, rate_roll=0, rate_yaw=0, dist_mm=0,
                 batt_mv=8000, mode=mode, owners=0, flags=1 << 7, last_rx_seq=0, limited=0,
                 tick_load=0, rx_err=0, epoch=epoch)
        f.update(kw)
        self.send("TELEMETRY", **f)

    def hello(self, epoch: int = 0, reset_cause: int = 0, proto_major: int = P.PROTO_MAJOR,
              proto_minor: int = P.PROTO_MINOR) -> None:
        self.send("HELLO", proto_major=proto_major, proto_minor=proto_minor, fw_build=0xABCD, reset_cause=reset_cause,
                  last_alive_tick=0, caps=0, max_payload=60, pose_depth=5, joint_count=11,
                  config_state=0, epoch=epoch)

    def event(self, name: str, arg: int = 0, epoch: int = 0, tick: int = 0) -> None:
        from kilo.link import consts

        if arg >= 0x8000:
            arg -= 0x10000
        self.send("EVENT", code=consts.EV[name], arg=arg, tick=tick, epoch=epoch)

    def ack(self, seq: int, type: int, status: int = 0) -> None:
        self.send("ACK", seq=seq, type=type, status=status)


def count(peer: "Peer", name: str) -> int:
    return len(peer.of(name))


FAST = dict(liveness_window_s=0.3, hello_solicit_window_s=0.3, reconnect_min_s=0.02,
            reconnect_max_s=0.1)


@pytest.fixture
def make_link():
    made: list[tuple[SerialLink, Peer]] = []

    def factory(stepped: bool = False, **cfg: Any) -> tuple[SerialLink, Peer]:
        """``stepped=True``: link and peer share a StepClock (``link.clock``);
        time moves only on ``link.clock.step(dt)``, which returns once the
        link's writer and the peer have caught up."""
        a, b = loopback_pair()
        conf = LinkConfig(**{**FAST, **cfg})
        clock = StepClock() if stepped else time.monotonic
        link = SerialLink(lambda: a, codec=KiloCodec(), messages=KiloMessages(), config=conf,
                          port_name="loopback", clock=clock)
        peer = Peer(b, clock=clock)
        link.mark_alive()
        link.start()
        if stepped:
            clock.attach(link.sync)
            clock.attach(peer.sync)
            assert peer.wait_for(lambda: peer.of("HELLO_REQ"), 2)
            clock.settle()  # the connect's HELLO_REQ (and first HEARTBEAT) are out and read
        made.append((link, peer))
        return link, peer

    yield factory
    for link, peer in made:
        link.stop()
        peer.stop()


def stepped_alive(link: SerialLink, seconds: float, dt: float = 0.01,
                  each: Callable[[], Any] | None = None) -> None:
    """The stepped ``keep_alive``: the mind stamps liveness before every step."""
    def tick() -> None:
        link.mark_alive()
        if each is not None:
            each()
    link.clock.run(seconds, dt, tick)


class Background:
    """Run ``fn()`` on a thread (a ``request()`` blocked on a StepClock while
    the test steps time). ``result()`` joins and returns or re-raises;
    ``ended_at`` is the link clock when it returned or raised."""

    def __init__(self, fn: Callable[[], Any], clock: Callable[[], float]):
        self.value: Any = None
        self.error: BaseException | None = None
        self.ended_at: float | None = None

        def run() -> None:
            try:
                self.value = fn()
            except BaseException as e:  # re-raised by result()
                self.error = e
            finally:
                self.ended_at = clock()
        self._t = threading.Thread(target=run, daemon=True)
        self._t.start()

    def done(self) -> bool:
        return not self._t.is_alive()

    def result(self, timeout: float = 2.0) -> Any:
        self._t.join(timeout)
        assert not self._t.is_alive(), "background call did not return"
        if self.error is not None:
            raise self.error
        return self.value


def keep_alive(link: SerialLink, seconds: float, period: float = 0.02) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.mark_alive()
        time.sleep(period)


# Slow tests in files that other work owns right now (marked here rather
# than with @pytest.mark.slow in the file); see the "slow" marker in pyproject.
_SLOW_ELSEWHERE = {
    "test_hardening.py": {"test_link_stats_snapshot_under_concurrent_counter_growth",
                          "test_reconnect_into_a_rebooting_body_does_not_stand_it_up"},
}


def pytest_collection_modifyitems(config, items):
    for item in items:
        if item.originalname in _SLOW_ELSEWHERE.get(item.path.name, ()):
            item.add_marker(pytest.mark.slow)


# ---- the host channel's key (kilo.hostkey) ----------------------------------------
# Every test gets a throwaway laptop key in $KILO_HOST_KEY (never the user's
# ~/.config/kilo/host_key); the fake minds know its public key (host_key fixture).

@pytest.fixture(scope="session")
def _session_host_key(tmp_path_factory):
    from kilo import hostkey

    key, _ = hostkey.init(tmp_path_factory.mktemp("kilo-key") / "host_key", "test@pytest")
    return key


@pytest.fixture(autouse=True)
def host_key(_session_host_key, monkeypatch):
    monkeypatch.setenv("KILO_HOST_KEY", str(_session_host_key.path))
    return _session_host_key


@pytest.fixture(autouse=True)
def _no_mdns_on_the_network(monkeypatch):
    """No test sends mDNS onto the real network (kilo.mdns): a host-only
    command run without --host must not find, and act on, the real Kilo.
    Tests of the resolver pass explicit targets (a fake responder on loopback)."""
    import kilo.mdns

    monkeypatch.setattr(kilo.mdns, "NETWORK_DISABLED", True)
    monkeypatch.setenv("KILO_MDNS_DISABLE", "1")
