"""Number tables read from CSV files, with straight-line interpolation between entries.

Outside its range a table keeps its edge value, so any input gives a finite answer.

This is plain Python on purpose: for a handful of single numbers it is faster than
NumPy, whose strength is large arrays.
"""

import csv
from bisect import bisect_right
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

from f22sim.contracts import ConfigError

TAGS = ("published", "estimated", "tuned")


class Axis:
    """The increasing input values of a table, for example angles of attack."""

    __slots__ = ("points", "_last_cell")

    def __init__(self, points: Sequence[float]) -> None:
        if len(points) < 2 or any(b <= a for a, b in zip(points, points[1:], strict=False)):
            raise ValueError("needs at least two values, each larger than the one before")
        self.points = tuple(points)
        self._last_cell = len(points) - 2

    def locate(self, value: float) -> tuple[int, float]:
        """Return (cell, fraction): how far `value` lies between two neighbouring points."""
        points = self.points
        if value <= points[0]:
            return 0, 0.0
        if value >= points[-1]:
            return self._last_cell, 1.0
        cell = bisect_right(points, value) - 1
        low = points[cell]
        return cell, (value - low) / (points[cell + 1] - low)


def blend_rows(rows, cell: int, fraction: float) -> list[float]:
    """Interpolate all columns at once between two neighbouring rows."""
    return [a + (b - a) * fraction for a, b in zip(rows[cell], rows[cell + 1], strict=True)]


def lookup(rows, i: int, row_fraction: float, j: int, column_fraction: float) -> float:
    """Interpolate between four neighbouring entries of a two-way table."""
    upper, lower = rows[i], rows[i + 1]
    a = upper[j] + (upper[j + 1] - upper[j]) * column_fraction
    b = lower[j] + (lower[j + 1] - lower[j]) * column_fraction
    return a + (b - a) * row_fraction


@dataclass(frozen=True, slots=True)
class CsvTable:
    """One file as written: the first column and first row are the inputs."""

    path: Path
    row_points: tuple[float, ...]
    column_names: tuple[str, ...]
    rows: tuple[tuple[float, ...], ...]

    def column_points(self) -> tuple[float, ...]:
        return tuple(_number(self.path, 1, name) for name in self.column_names)

    def convert(self, change: Callable[[float], float]) -> tuple[tuple[float, ...], ...]:
        return tuple(tuple(change(value) for value in row) for row in self.rows)

    def axis(self, points: Sequence[float], scale: float = 1.0) -> Axis:
        try:
            return Axis([point * scale for point in points])
        except ValueError as error:
            raise ConfigError(f"{self.path}: the row of column headings {error}") from None


def load_csv(path: Path) -> CsvTable:
    """Read a table. Lines starting with # are notes; '# tag:' and '# source:' are required."""
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError as error:
        raise ConfigError(f"{path}: cannot read this file ({error.strerror})") from error
    except UnicodeDecodeError as error:
        raise ConfigError(f"{path}: not a text file: {error}") from error

    _check_origin(path, [line[1:].strip() for line in lines if line.startswith("#")])
    numbered = [(n, r) for n, r in enumerate(csv.reader(lines), 1) if r and r[0][:1] != "#"]
    if len(numbered) < 3:
        raise ConfigError(f"{path}: needs a heading row and at least two rows of numbers")

    heading = numbered[0][1]
    row_points, rows = [], []
    for line_number, cells in numbered[1:]:
        if len(cells) != len(heading):
            raise ConfigError(
                f"{path}: line {line_number} has {len(cells)} entries, expected {len(heading)}"
            )
        first, *rest = (_number(path, line_number, cell) for cell in cells)
        row_points.append(first)
        rows.append(tuple(rest))
    if any(b <= a for a, b in zip(row_points, row_points[1:], strict=False)):
        raise ConfigError(f"{path}: each value in the first column must be larger than the last")
    names = tuple(name.strip() for name in heading[1:])
    return CsvTable(path, tuple(row_points), names, tuple(rows))


def _check_origin(path: Path, notes: list[str]) -> None:
    origin = {}
    for note in notes:
        key, _, value = note.partition(":")
        origin.setdefault(key.strip(), value.strip())
    if origin.get("tag") not in TAGS:
        raise ConfigError(f"{path}: needs a line '# tag:' followed by one of {', '.join(TAGS)}")
    if not origin.get("source"):
        raise ConfigError(f"{path}: needs a line '# source:' saying where the numbers come from")


def _number(path: Path, line_number: int, text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        value = float("nan")
    if not isfinite(value):
        raise ConfigError(f"{path}: line {line_number} has {text!r} where a number belongs")
    return value
