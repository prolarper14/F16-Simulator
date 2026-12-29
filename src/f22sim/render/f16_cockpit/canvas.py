"""A small drawing program for instrument faces. Everything is measured in inches.

The letters are drawn from strokes, like the plain engraved lettering on real aircraft
panels, so no font file is needed.
"""

from functools import lru_cache
from math import cos, radians, sin

import numpy as np
from panda3d.core import SamplerState, Texture

type Paint = tuple[float, float, float]

WHITE: Paint = (0.90, 0.90, 0.86)
BLACK: Paint = (0.036, 0.036, 0.040)

# Each letter lies on a grid 4 wide and 6 high. "06 00 40" joins three grid points, and a
# comma lifts the pen.
_O = "16 05 01 10 30 41 45 36 16"
_P = "00 06 36 45 44 33 03"
_STROKES = {
    "A": "00 26 40,12 32", "B": "00 06 36 45 44 33 03,33 42 41 30 00",
    "C": "45 36 16 05 01 10 30 41", "D": "00 06 26 44 42 20 00", "E": "46 06 00 40,03 33",
    "F": "46 06 00,03 33", "G": "45 36 16 05 01 10 30 41 43 23", "H": "00 06,40 46,03 43",
    "I": "20 26", "J": "36 31 20 10 01", "K": "00 06,46 02,13 40", "L": "06 00 40",
    "M": "00 06 22 46 40", "N": "00 06 40 46", "O": _O, "P": _P, "Q": f"{_O},22 40",
    "R": f"{_P},23 40", "S": "45 36 16 05 04 13 33 42 41 30 10 01", "T": "06 46,26 20",
    "U": "06 01 10 30 41 46", "V": "06 20 46", "W": "06 10 24 30 46", "X": "00 46,06 40",
    "Y": "06 23 46,23 20", "Z": "06 46 00 40", "0": _O, "1": "15 26 20",
    "2": "05 16 36 45 44 00 40", "3": "05 16 36 45 44 33 23,33 42 41 30 10 01",
    "4": "30 36 02 42", "5": "46 06 04 34 43 41 30 10 01",
    "6": "45 36 16 05 01 10 30 41 42 33 03", "7": "06 46 10",
    "8": "13 04 05 16 36 45 44 33 13 02 01 10 30 41 42 33",
    "9": "01 10 30 41 45 36 16 05 04 13 43", "-": "13 33", "+": "13 33,22 24", ".": "20 20",
    "/": "00 46", "%": "00 46,05 06 16 15 05,30 31 41 40 30", ":": "21 21,24 24",
    "&": "40 05 16 25 01 10 20 42",
}  # fmt: skip
_LETTER_WIDTH = 0.56  # of the height
_LETTER_STEP = 0.80


def _glyph(letter: str) -> list[np.ndarray]:
    """Strokes with a height of 1, centred on the letter."""
    lines = []
    for line in _STROKES[letter].split(","):
        points = np.array([(int(p[0]), int(p[1])) for p in line.split()], dtype=float)
        lines.append((points - (2, 3)) * (_LETTER_WIDTH / 4, 1 / 6))
    return lines


def _stroke_strength(x, y, lines, half_width: float) -> np.ndarray:
    """1 on the line, 0 away from it, with a soft edge one pixel wide. All in pixels."""
    nearest = np.full(np.broadcast(x, y).shape, 1e9, dtype=np.float32)
    for line in lines:
        for (ax, ay), (bx, by) in zip(line, line[1:], strict=False):
            dx, dy = bx - ax, by - ay
            along = ((x - ax) * dx + (y - ay) * dy) / max(dx * dx + dy * dy, 1e-9)
            along = np.clip(along, 0.0, 1.0)
            squared = (x - ax - along * dx) ** 2 + (y - ay - along * dy) ** 2
            np.minimum(nearest, squared, out=nearest)
    return np.clip(half_width + 0.5 - np.sqrt(nearest), 0.0, 1.0)


@lru_cache(maxsize=4000)
def _letter_picture(letter: str, height_px: float, weight: float) -> np.ndarray:
    size = int(height_px) // 2 + 2
    y, x = np.mgrid[size : -size - 1 : -1, -size : size + 1].astype(np.float32)
    lines = [line * height_px for line in _glyph(letter)]
    return _stroke_strength(x, y, lines, max(height_px * weight / 2, 0.45))


class Canvas:
    """`left` and `top` are the coordinates of the upper left corner; y points up."""

    def __init__(self, left, top, width, height, sharpness: float, colour: Paint) -> None:
        self.left, self.top, self.width, self.height = left, top, width, height
        self.sharpness = sharpness  # pixels per inch
        self.pixels = np.empty(
            (round(height * sharpness), round(width * sharpness), 3), dtype=np.float32
        )
        self.pixels[:] = colour

    def _px(self, x, y):
        return (x - self.left) * self.sharpness, (self.top - y) * self.sharpness

    def _area(self, x0, y0, x1, y1):
        """Pixel centres inside a box, and the matching part of the picture."""
        rows, columns = self.pixels.shape[:2]
        x0, x1 = max(int(x0) - 1, 0), min(int(x1) + 2, columns)
        y0, y1 = max(int(y0) - 1, 0), min(int(y1) + 2, rows)
        x = np.arange(x0, max(x1, x0), dtype=np.float32)[None, :] + 0.5
        y = np.arange(y0, max(y1, y0), dtype=np.float32)[:, None] + 0.5
        return x, y, self.pixels[y0 : max(y1, y0), x0 : max(x1, x0)]

    @staticmethod
    def _mix(part, strength, colour) -> None:
        part += (np.asarray(colour, dtype=np.float32) - part) * strength[..., None]

    def rect(self, x, y, width, height, colour, corner: float = 0.0) -> None:
        """Centred on (x, y)."""
        cx, cy = self._px(x, y)
        hw, hh = width * self.sharpness / 2, height * self.sharpness / 2
        r = corner * self.sharpness
        px, py, part = self._area(cx - hw, cy - hh, cx + hw, cy + hh)
        dx, dy = np.abs(px - cx) - (hw - r), np.abs(py - cy) - (hh - r)
        outside = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)
        self._mix(part, np.clip(r + 0.5 - outside, 0, 1), colour)

    def disc(self, x, y, radius, colour) -> None:
        self.ring(x, y, radius / 2, radius, colour)

    def ring(self, x, y, radius, width, colour) -> None:
        """A circle drawn with a pen of this width."""
        cx, cy = self._px(x, y)
        r, half = radius * self.sharpness, width * self.sharpness / 2
        px, py, part = self._area(cx - r - half, cy - r - half, cx + r + half, cy + r + half)
        away = np.abs(np.hypot(px - cx, py - cy) - r)
        self._mix(part, np.clip(half + 0.5 - away, 0, 1), colour)

    def line(self, points, width, colour) -> None:
        line = [self._px(*p) for p in points]
        half = max(width * self.sharpness / 2, 0.45)
        xs, ys = zip(*line, strict=True)
        px, py, part = self._area(min(xs) - half, min(ys) - half, max(xs) + half, max(ys) + half)
        if part.size:
            self._mix(part, _stroke_strength(px, py, [line], half), colour)

    def polygon(self, points, colour) -> None:
        """Any shape without dents."""
        corners = [self._px(*p) for p in points]
        xs, ys = zip(*corners, strict=True)
        px, py, part = self._area(min(xs), min(ys), max(xs), max(ys))
        middle_x, middle_y = sum(xs) / len(xs), sum(ys) / len(ys)
        strength = np.ones(part.shape[:2], dtype=np.float32)
        for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1], strict=True):
            length = max(np.hypot(bx - ax, by - ay), 1e-6)
            side = ((bx - ax) * (middle_y - ay) - (by - ay) * (middle_x - ax)) / length
            inside = ((bx - ax) * (py - ay) - (by - ay) * (px - ax)) / length * np.sign(side)
            strength = np.minimum(strength, np.clip(inside + 0.5, 0, 1))
        self._mix(part, strength, colour)

    def stripes(self, x, y, width, height, corner: float = 0.0) -> None:
        """The yellow and black edging of emergency controls."""
        cx, cy = self._px(x, y)
        hw, hh = width * self.sharpness / 2, height * self.sharpness / 2
        px, py, part = self._area(cx - hw, cy - hh, cx + hw - 2, cy + hh - 2)
        band = ((px + py) / (0.16 * self.sharpness)) % 2.0
        part[:] = np.where(band[..., None] < 1.0, (0.85, 0.60, 0.05), BLACK)

    def text(self, words: str, x, y, height, colour=WHITE, align="centre", weight=0.15,
             turn_deg: float = 0.0) -> None:  # fmt: skip
        """`y` is the middle of the letters. `turn_deg` is clockwise."""
        step = height * _LETTER_STEP
        # A full stop is narrow, so "1.2" does not look like "1 . 2".
        places, edge = [], 0.0
        for letter in words:
            room = 0.55 if letter == "." else 1.0
            places.append(edge + room / 2)
            edge += room
        start = {"centre": -edge / 2, "left": -0.15, "right": 0.15 - edge}[align]
        c, s = cos(radians(turn_deg)), sin(radians(turn_deg))
        for place, letter in zip(places, words, strict=True):
            if letter == " ":
                continue
            offset = (start + place) * step
            pen = weight * 1.8 if letter == "." else weight  # a full stop must stay visible
            cx, cy = self._px(x + offset * c, y - offset * s)
            if turn_deg:
                self._turned_letter(letter, cx, cy, height, colour, pen, c, s)
                continue
            picture = _letter_picture(letter, round(height * self.sharpness, 1), pen)
            half = picture.shape[0] // 2
            row, column = int(cy) - half, int(cx) - half
            rows, columns = self.pixels.shape[:2]
            r0, c0 = max(row, 0), max(column, 0)
            r1, c1 = min(row + 2 * half + 1, rows), min(column + 2 * half + 1, columns)
            if r1 > r0 and c1 > c0:
                seen = picture[r0 - row : r1 - row, c0 - column : c1 - column]
                self._mix(self.pixels[r0:r1, c0:c1], seen, colour)

    def _turned_letter(self, letter, cx, cy, height, colour, weight, c, s) -> None:
        size = height * self.sharpness
        lines = []
        for line in _glyph(letter):
            x, y = line[:, 0] * size, line[:, 1] * size
            lines.append(np.stack([cx + x * c + y * s, cy + x * s - y * c], axis=1))
        px, py, part = self._area(cx - size, cy - size, cx + size, cy + size)
        if part.size:
            strength = _stroke_strength(px, py, lines, max(size * weight / 2, 0.45))
            self._mix(part, strength, colour)

    def screw(self, x, y, radius: float = 0.09) -> None:
        self.disc(x, y, radius, (0.10, 0.10, 0.11))
        self.ring(x, y, radius, 0.02, (0.22, 0.22, 0.23))
        self.line([(x - radius / 2, y - radius / 2), (x + radius / 2, y + radius / 2)], 0.02, BLACK)

    def at_angle(self, x, y, radius, angle_deg) -> tuple[float, float]:
        """A point on a dial: degrees clockwise from the top."""
        return x + radius * sin(radians(angle_deg)), y + radius * cos(radians(angle_deg))

    def texture(self, name: str) -> Texture:
        rows, columns = self.pixels.shape[:2]
        texture = Texture(name)
        texture.setup2dTexture(columns, rows, Texture.T_unsigned_byte, Texture.F_rgb8)
        # Panda3D wants the bottom row first, and blue before green and red.
        data = (np.clip(self.pixels[::-1, :, ::-1], 0, 1) * 255 + 0.5).astype(np.uint8)
        texture.setRamImage(data.tobytes())
        texture.setWrapU(SamplerState.WM_clamp)
        texture.setWrapV(SamplerState.WM_repeat)  # number wheels and tapes turn round
        texture.setMinfilter(SamplerState.FT_linear_mipmap_linear)
        texture.setMagfilter(SamplerState.FT_linear)
        texture.setAnisotropicDegree(8)
        return texture
