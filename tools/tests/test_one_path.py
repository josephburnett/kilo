"""One path for every move: in the Pi's sources only the request module (kernel/mind/request/) starts the trick
player or the walker or stops them, asks the maker, or sends a posture goal. The compiler holds the first three (their
start and ask are private, the module their friend); this scan holds them too, and the posture goal, which any
code holding the link could otherwise write. The walker and the trick player send the posture goal of a move
the module started (the STANCE a walk begins from, a play's end posture) through the module's one writer."""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SOURCES = (REPO / "kernel" / "mind", REPO / "kernel" / "src")
SKIP = ("third_party", "proto")

# what may appear where (paths relative to kernel/)
RULES = (
    ("a trick player's or a walker's start", re.compile(r"\b\w*(?:player|walker)\w*(?:\(\))?\s*(?:\.|->)\s*start\s*\("),
     {"mind/request/request.cpp"}),
    ("a trick player's or a walker's stop", re.compile(r"\b\w*(?:player|walker)\w*\s*(?:\(\))?\s*(?:\.|->)\s*(?:abort|halt|stop|cancel)\s*\("),
     {"mind/request/request.cpp"}),
    ("the maker's ask", re.compile(r"\b\w*maker\w*(?:\(\))?\s*(?:\.|->)\s*ask\s*\("), {"mind/request/request.cpp"}),
    ("a SET_POSTURE goal written", re.compile(r"set_goal\s*\(\s*KILO_MSG_SET_POSTURE\b"), {"mind/request/goal.cpp"}),
    ("the posture goal's writer called", re.compile(r"\bsend_posture\s*\("),
     {"mind/request/goal.h", "mind/request/goal.cpp", "mind/request/request.cpp", "mind/engine/walker.cpp",
      "mind/tricks/player.cpp"}),
    ("the host tests' way into the engines", re.compile(r"\bEngineTestAccess\b(?!;)"), set()),
)
FRIEND = re.compile(r"^\s*(?:friend\s+)?struct\s+(?:kilo::)?EngineTestAccess;")


def strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", lambda m: "\n" * m.group(0).count("\n"), text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def hits(rel: str, text: str) -> list[str]:
    out = []
    lines = strip_comments(text).split("\n")
    for what, rx, allowed in RULES:
        if rel in allowed:
            continue
        for n, line in enumerate(lines, 1):
            if FRIEND.match(line):
                continue
            if rx.search(line):
                out.append(f"{rel}:{n}: {what}: {line.strip()}")
    return out


def sources() -> list[Path]:
    return sorted(p for d in SOURCES for p in d.rglob("*")
                  if p.suffix in (".h", ".cpp", ".c") and not any(s in p.relative_to(d).parts for s in SKIP))


def test_only_the_request_module_starts_a_move() -> None:
    found = []
    for p in sources():
        found += hits(p.relative_to(REPO / "kernel").as_posix(), p.read_text())
    assert not found, "a second path round the request module:\n" + "\n".join(found)


def test_the_scan_finds_a_second_path() -> None:
    """Each rule sees what it is for, outside the files allowed it; a comment is not code."""
    planted = """
      play_ = m_.player_.start(*made->trick);
      m_pMind->walker ().abort ();
      const char* err = walker_.start(g);
      ticket_ = maker_.ask(a);
      link_.set_goal(KILO_MSG_SET_POSTURE, (const uint8_t*)&g, sizeof g);
      request::send_posture(link_, KILO_POSTURE_REST, 0, 0);
      return kilo::EngineTestAccess::play(p, t);
      // player_.start(t) in a comment
    """
    found = hits("mind/mind.cpp", planted)
    assert len(found) == 7, found
    assert hits("mind/request/request.cpp", "x = walker_.start(g); t = maker_.ask(a);") == []
    assert hits("mind/tricks/player.h", "  friend struct kilo::EngineTestAccess;") == []
