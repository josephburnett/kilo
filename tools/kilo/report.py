"""What a command did and found, in one structure: each step with a code and its facts, in order.

    said = Report("update", args.json)
    said.say("SENT", f"{n} bytes sent", bytes=n)          # printed as it comes: "update: ..."
    said.problem("NOT_BACK", "...", waited_s=30)           # on stderr: "kilo update: ..."
    return said.end(EXIT_OK)                               # --json: the structure on stdout, the lines on stderr

    code = told(args.json, lambda did: work(args, did))    # the same for a command that fills in one dict

A line is for a person and may change; tools and tests read the code and the facts.
"""

from __future__ import annotations

import contextlib
import json
import sys
from typing import Any, Callable


def told(as_json: bool, do: Callable[[dict[str, Any]], int]) -> int:
    """do(did) fills in what it found or did; as_json: that goes to stdout as one object, and what is said on the way to stderr."""
    did: dict[str, Any] = {}
    if not as_json:
        return do(did)
    with contextlib.redirect_stdout(sys.stderr):
        code = do(did)
    if did:
        print(json.dumps(did, indent=1, default=str))
    return code


class Report:
    def __init__(self, command: str, as_json: bool = False) -> None:
        self.command, self.as_json = command, as_json
        self.steps: list[dict[str, Any]] = []
        self.facts: dict[str, Any] = {}  # of the whole, beside the steps

    def say(self, step: str, line: str | None, **facts: Any) -> None:
        """A step, and its line (None: nothing to tell a person)."""
        self.steps.append({"step": step, **facts})
        if line is not None:
            print(f"{self.command}: {line}", flush=True, file=sys.stderr if self.as_json else sys.stdout)

    def problem(self, step: str, line: str, **facts: Any) -> None:
        self.steps.append({"step": step, "problem": True, **facts})
        print(f"kilo {self.command}: {line}", file=sys.stderr)

    def end(self, code: int) -> int:
        if self.as_json:
            print(json.dumps({"ok": code == 0, **self.facts, "steps": self.steps}, indent=1, default=str))
        return code
