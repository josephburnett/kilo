# Notes for whoever carries on `held-by-a-hand`

Not part of Kilo and not to be merged. Delete this branch when that work is done.

- `review-round3.md`, `review-round4.md`: the two independent reviews (of d3e9247b and 7853d46d).
- `trial.cpp`, `taken.h`, `mk.sh`, `sweep.py`: the program that measured the slides, carries, small tops, lifts and distances.
  Put them in `scratch/` of a worktree and change the path `W` in `mk.sh` and `sweep.py`. `bash mk.sh NAME`, then
  `python sweep.py NAME slide,carry,table,rooms,far`.
- `neck-671-on-13222397.patch`: the head-turn trial of worklist 671, against 13222397. It also holds older forms of changes
  that are on main by now: only `view_sd_deg` / `views_apart` are the trial.
- `judge.py`, `noview.py`: how boots 60 and 61 were judged. They need the private pictures, which are on the laptop only.
