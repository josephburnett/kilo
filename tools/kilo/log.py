"""Where every kilo log, recording and download goes by default: the repository's data/ folder (data/README.md),
found from this file's place in the checkout, so both machines commit what they fetch."""

from pathlib import Path

DEFAULT_DIR = Path(__file__).resolve().parents[2] / "data"
DEFAULT_DIR_TEXT = str(DEFAULT_DIR)
