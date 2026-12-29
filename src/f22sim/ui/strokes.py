"""Letters and digits drawn with straight lines, as the real HUD's electron beam draws them.

Our own design. One letter is a list of pen lines on a grid 4 wide and 6 high, starting at
its lower left corner. "04 24" is one pen line through those two points.
"""

from collections.abc import Iterable

import numpy as np

CHAR_HEIGHT_DEG = 0.60  # tuned for reading at 1280x720; photographs show about 0.43
CHAR_WIDTH_DEG = 0.36
CHAR_ADVANCE_DEG = 0.47
COMMA_ADVANCE_DEG = 0.20

_PEN_LINES = {
    "0": ["10 30 41 45 36 16 05 01 10"],
    "1": ["15 26 20", "10 30"],
    "2": ["05 16 36 45 44 00 40"],
    "3": ["06 36 45 44 33 13", "33 42 41 30 00"],
    "4": ["30 36 02 42"],
    "5": ["46 06 03 33 42 41 30 00"],
    "6": ["36 16 05 01 10 30 41 42 33 03"],
    "7": ["06 46 20"],
    "8": ["13 04 05 16 36 45 44 33 13 02 01 10 30 41 42 33"],
    "9": ["10 30 41 45 36 16 05 04 13 43"],
    "-": ["03 43"],
    "A": ["00 04 26 44 40", "02 42"],
    "C": ["45 36 16 05 01 10 30 41"],
    "N": ["00 06 40 46"],
    "V": ["06 20 46"],
}
_NARROW = {".": ["00 10 11 01 00"]}
_GRID = np.array([CHAR_WIDTH_DEG / 4, CHAR_HEIGHT_DEG / 6])


def lines_through(points: Iterable[tuple[float, float]]) -> np.ndarray:
    """The separate lines, shape (n, 2, 2), of one pen line through these points."""
    p = np.asarray(list(points), dtype=float)
    return np.stack([p[:-1], p[1:]], axis=1)


def _glyph(pen_lines: list[str]) -> np.ndarray:
    parts = [lines_through((int(p[0]), int(p[1])) for p in pen.split()) for pen in pen_lines]
    return np.concatenate(parts) * _GRID


_GLYPHS = {name: _glyph(pens) for name, pens in (_PEN_LINES | _NARROW).items()}
# The tail hangs below the line, or at 1280x720 it would look like a point.
_GLYPHS[","] = lines_through([(1, 1), (1, 0), (-0.2, -1.4)]) * _GRID


def text_width(text: str) -> float:
    """From the left edge of the first letter to the right edge of the last, in degrees."""
    advances = sum(COMMA_ADVANCE_DEG if c in ".," else CHAR_ADVANCE_DEG for c in text)
    return max(advances - (CHAR_ADVANCE_DEG - CHAR_WIDTH_DEG), 0.0)


def text_lines(text: str, x: float, y: float, align: float = 0.0) -> np.ndarray:
    """Lines for `text`, with its middle at height y.

    align 0 starts the text at x, 0.5 centres it there and 1 ends it there.
    """
    x -= align * text_width(text)
    parts = [np.empty((0, 2, 2))]
    for c in text:
        parts.append(_GLYPHS[c] + (x, y - CHAR_HEIGHT_DEG / 2))
        x += COMMA_ADVANCE_DEG if c in ".," else CHAR_ADVANCE_DEG
    return np.concatenate(parts)
