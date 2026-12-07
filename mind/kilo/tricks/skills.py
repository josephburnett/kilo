"""The names of the moves the mind's movement engine makes, for the laptop's tools.

Every move Kilo plays is the engine's (kernel/mind/engine/), made from the one body model when it is asked
for; there is no recorded trick library. This module only names them: the laptop's `kilo trick NAME` and
the calibration's table of asked angles use the names, the personality's alive.tricks must be among them.
"""

from __future__ import annotations

# The original firmware's tricks the engine plays from legacy/InstinctNybble.h (kernel/mind/engine/
# skill_table.cpp): Kilo name -> the original's token, in that table's order
# (mind/tests/test_tricks.py holds the two equal).
ENGINE_SKILLS = {
    "angry": "ang", "boxing": "bx", "cheers": "chr", "check_around": "ck", "come_here": "cmh", "dig": "dg",
    "high_five": "fiv", "good_boy": "gdb", "handstand": "hds", "hug": "hg", "hi": "hi", "handshake": "hsk",
    "hands_up": "hu", "kick": "kc", "nod": "nd", "play_dead": "pd", "push_up": "pu", "scratch": "scrh",
    "sniff": "snf", "table": "tbl", "wave_head": "wh", "butt_up": "buttUp",
}

# The engine's own designed moves the random mode plays (kernel/mind/behaviour/alive.cpp): the face wash
# (engine/paw.h), the pee (engine/pee.h) and the stretch (engine/stretch.h), each from SIT or STAND.
ENGINE_MOVES = ("wash_face", "pee", "stretch")
# Each plays under the name of its variant (a recording's trick MARK: kernel engine/paw.cpp, pee.cpp and
# stretch.cpp set it), and is asked for, judged for the battery and tabled by the name above.
ENGINE_MOVE_VARIANTS = {
    "paw_wash": "wash_face", "paw_wash_sit": "wash_face", "pee_stand": "pee", "pee_sit": "pee",
    "stretch_stand": "stretch", "stretch_sit": "stretch",
}

# What the personality's alive.tricks may name.
ALIVE_TRICKS = frozenset(ENGINE_MOVES) | frozenset(ENGINE_SKILLS)
