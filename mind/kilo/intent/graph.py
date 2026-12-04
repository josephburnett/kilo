"""Which step leads from the state Kilo is in to the one he is asked for.

The nodes are the states of kilo.intent.estimate, the goals STANDING,
SITTING and RESTING. An EDGE is one step:

  ENGINE       between standing, sitting and resting: the move the movement
               engine works out from the body model when it is asked
               (kernel/mind/engine/posture.h, docs/movement-engine.md step 3:
               from the posture he is in, staged so that his weight stays
               furthest inside what carries him, through another posture
               when that keeps more, at the tempo asked), played by the trick
               player. If the engine finds no way, the mind uses the body's
               own posture change instead and says so;
  POSTURE      the body's own posture change (SET_POSTURE): every joint
               straight to the posture's angle. From UNKNOWN (settled,
               upright enough, but in no pose the model knows);
  RIGHT        from a side or his back (docs/righting.md): the get-up the
               movement engine makes from the model for each try (the pop,
               kernel/mind/engine/pop.h: a throw over one side, caught on his
               feet), played by the trick player as a FALL_OK trick. Nose or
               tail down (ON_END): no step (the intent gives up).

``next_edge(state, goal)`` is the first edge of the shortest chain (fewest
edges; ENGINE before POSTURE among equals; the table's order after that).
kernel/mind/intent/gen_intent.py writes the edges and the next-step table
into the mind (intent.gen.cpp), so the C++ only looks them up. (Until
2026-12-04 a build without the righting experiment had a WAIT_REFLEX edge
instead: wait for a hand. The get-up is standard now.)
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum

from kilo.intent import estimate as E
from kilo.tricks.model import Posture

State = E.State
GOALS = (State.STANDING, State.SITTING, State.RESTING)
END = {State.STANDING: Posture.STAND, State.SITTING: Posture.SIT, State.RESTING: Posture.REST}


class Kind(IntEnum):
    NONE = 0
    ENGINE = 1
    POSTURE = 2
    RIGHT = 4               # (3 was WAIT_REFLEX, gone 2026-12-04)


@dataclass(frozen=True)
class Edge:
    src: State
    dst: State
    kind: Kind
    move: str = ""          # RIGHT: the move's name ("pop": the engine makes it)
    posture: int = 0        # POSTURE: the SET_POSTURE code


# From a side or his back, the get-up the engine makes from the model each try (the pop,
# kernel/mind/engine/pop.h: a throw over one side, caught on his feet), meaning to leave him standing;
# which side and how hard is the engine's choice per try. Nose or tail down: nothing (the intent gives up).
RIGHTING = ((State.ON_RIGHT_SIDE, "pop", State.STANDING),
            (State.ON_LEFT_SIDE, "pop", State.STANDING),
            (State.ON_BACK, "pop", State.STANDING))


def edges() -> list[Edge]:
    out = [Edge(a, b, Kind.ENGINE) for a in GOALS for b in GOALS if a != b]
    for s, name, to in RIGHTING:
        out.append(Edge(s, to, Kind.RIGHT, move=name))
    for b in GOALS:
        out.append(Edge(State.UNKNOWN, b, Kind.POSTURE, posture=int(END[b])))
    return out


def next_edge(state: State, goal: State, es: list[Edge] | None = None) -> int:
    """The index (in edges()) of the first step from ``state`` to ``goal``; -1: none (already
    there, MOVING, or no way)."""
    es = es if es is not None else edges()
    if state == goal or state == State.MOVING:
        return -1
    # breadth first over the edges, each state's edges in (ENGINE, POSTURE, RIGHT), then table order
    order = sorted(range(len(es)), key=lambda i: (int(es[i].kind), i))
    first = {state: -1}
    queue = [state]
    while queue:
        s = queue.pop(0)
        for i in order:
            e = es[i]
            if e.src != s or e.dst in first:
                continue
            first[e.dst] = i if s == state else first[s]
            if e.dst == goal:
                return first[e.dst]
            queue.append(e.dst)
    return -1


def next_table(es: list[Edge] | None = None) -> list[list[int]]:
    """next_edge for every state (rows, E.State order) and goal (columns, GOALS order)."""
    es = es if es is not None else edges()
    return [[next_edge(s, g, es) for g in GOALS] for s in State]


def posture_name(code: int) -> str:
    return Posture(code).name.lower()


def describe(es: list[Edge] | None = None) -> str:
    es = es if es is not None else edges()
    out = []
    for i, e in enumerate(es):
        what = {Kind.ENGINE: "the engine's move (made from the model when asked)",
                Kind.POSTURE: f"the body's own change to {posture_name(e.posture)}",
                Kind.RIGHT: f"the engine's get-up ({e.move})"}[e.kind]
        out.append(f"{i:2d} {e.src.name:14s} -> {e.dst.name:13s} {what}")
    t = next_table(es)
    out.append("first step, by state and goal (" + ", ".join(g.name for g in GOALS) + "):")
    for s in State:
        out.append(f"   {s.name:14s} " + " ".join(f"{v:3d}" for v in t[int(s)]))
    return "\n".join(out)


if __name__ == "__main__":
    print(describe())
