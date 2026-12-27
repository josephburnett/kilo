import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
for p in (HERE.parent / "py", HERE.parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import gen  # noqa: E402

gen.generate()
