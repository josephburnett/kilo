"""Test plumbing: the frozen model, the core library, and nothing of the person's own (key, network).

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

import pytest  # noqa: E402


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
