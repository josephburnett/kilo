play: none: on the bench, not powered
source: the owner's own measurement with calipers, 2026-10-11, as the session with him wrote it down that day (commit ded3c1d8, its docs/p2-hardware-test-results.md, section 1)

His legs and body, in mm:

| What | Read | The model's number |
|---|---|---|
| upper leg, shoulder axle to knee axle, all four | 45 | `params.leg_l1_mm` 45 |
| lower leg, knee axle to its tip, all four | 56 | |
| the foot, a disc: its radius | 6 | |
| lower leg, knee axle to the middle of the foot's disc | 50 | `params.leg_l2_mm` 50 |
| body, front shoulder axle to back shoulder axle | 123 | `params.leg_lb_mm` 123 |
| left foot's middle to the right foot's | 65 | not used: the model has 70 (`params.leg_w_mm`) |

The front knees bend back, the back knees forward.

How sure: whole millimetres, each read once as far as it was written down;
how far one reading is from the next is not known. "All four legs measured
the same." The width between the feet was read as 65 here; the model has 70,
from a tape and from what predicts the recordings best, and no file says when
the tape was read. The feet stand 132 to 133 apart front to back, by a tape
and by the self-measurement, where the shoulder axles are 123: what was
written down on 2026-10-11 has only the axles (worklist 4).
