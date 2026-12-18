"""Read the logs that a bench session writes. Used by the question scripts."""

from __future__ import annotations

import csv
import gzip
from pathlib import Path
from typing import NamedTuple


class LoggedFrame(NamedTuple):
    ns: int  # time.monotonic_ns() on the host
    tx: bool  # True = sent by us, False = received
    data: bytes  # CAN data bytes, checksum included


def load_can_log(stem: str | Path) -> list[LoggedFrame]:
    """Load <stem>.can.csv, the driver's frame log."""
    with open(f"{stem}.can.csv", newline="") as file:
        return [
            LoggedFrame(int(row["mono_ns"]), row["dir"] == "TX", bytes.fromhex(row["data"]))
            for row in csv.DictReader(file)
        ]


def load_encoder_log(stem: str | Path) -> list[tuple[int, int, int]]:
    """Load <stem>.encoder.csv (or .csv.gz) as (host_ns, esp_us, count) rows."""
    path = Path(f"{stem}.encoder.csv")
    opener = open if path.exists() else gzip.open
    with opener(path if path.exists() else f"{path}.gz", "rt", newline="") as file:
        return [tuple(map(int, row)) for row in list(csv.reader(file))[1:]]


def percentile(values: list[float], fraction: float) -> float:
    """Nearest-rank percentile; fraction 0.5 is the median."""
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))]
