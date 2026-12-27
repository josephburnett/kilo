"""Kilo log replay and analysis.

- ``reader.load(path)``: link JSONL, monitor JSONL, or a raw
  ``.kilolog`` -> ``LogData`` (telemetry samples, events, link counters);
- ``kilolog``: the raw frame log format, ``KilologWriter`` and its reader;
- ``analysis``: ``summary``, ``replay`` through the mind's detectors,
  ``plot`` (matplotlib, else CSV).

Command line: ``python -m kilo.logs {summary,replay,plot,states ...} FILE ...``.
"""

from kilo.logs.kilolog import KilologWriter, read_kilolog
from kilo.logs.reader import LogData, LogEvent, TelemetrySample, load

__all__ = ["KilologWriter", "LogData", "LogEvent", "TelemetrySample", "load", "read_kilolog"]
