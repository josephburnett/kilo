"""The Makefile at the top: what a person types. Each target's own work is tested where it is done."""

import re
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
TARGETS = re.findall(r"^([a-z-]+):.*?## ", (REPO / "Makefile").read_text(), re.M)


def make(*argv: str) -> subprocess.CompletedProcess:
    return subprocess.run(["make", *argv], cwd=REPO, capture_output=True, text=True)


def test_alone_it_only_prints_what_there_is():
    r = make()
    assert r.returncode == 0 and TARGETS and all(f"  make {t} " in r.stdout for t in TARGETS), r.stdout + r.stderr
    assert make("-n").stdout == make("-n", "help").stdout  # nothing else is what `make` alone does


def test_every_target_is_there_and_what_it_runs_is():
    for t in TARGETS:
        r = make("-n", t, "BOOT=1")
        assert r.returncode == 0, f"{t}: {r.stderr}"
        for tool in re.findall(r"(?:^|\s|bash )((?:tools|body|protocol|kernel)/[\w./-]+\.sh)", r.stdout):
            assert (REPO / tool).is_file(), f"{t}: no {tool}"


def test_what_is_about_a_start_asks_which():
    for t in ("report", "export-run", "play-run"):
        r = make(t, "BOOT=")
        assert r.returncode != 0 and "which start?" in r.stdout
