"""The protocol, as Python: the modules of protocol/py at the top of this checkout, under this package's name.

``kilo_protocol`` and ``kilo_streams`` are generated from the spec, ``kilo_link_codec`` is the framing and
``kilo_spec`` loads the spec itself. Importing the package brings the generated ones up to date first
(protocol/gen.py generate(), which only reads when nothing changed), so no stale number can be imported.
"""
import importlib.util
from pathlib import Path

_PROTOCOL = Path(__file__).resolve().parents[3] / "protocol"
_spec = importlib.util.spec_from_file_location("_kilo_protocol_gen", _PROTOCOL / "gen.py")
_gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_gen)
generate = _gen.generate  # again, for a tool that writes the spec or is about to build from it
generate()
__path__.append(str(_PROTOCOL / "py"))
