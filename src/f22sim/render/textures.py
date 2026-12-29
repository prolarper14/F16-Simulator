"""Makes the ground pictures from random numbers. Nothing is downloaded.

All pictures repeat without a visible join, and the fixed seeds make the world the
same on every start.
"""

import numpy as np
from panda3d.core import SamplerState, Texture

FIELD_TILE_M = 8192.0  # real size of the farmland picture before it repeats

# Red, green, blue from 0 to 1.
_CROPS = np.array(
    [
        (0.34, 0.44, 0.20),
        (0.40, 0.49, 0.22),
        (0.29, 0.39, 0.18),
        (0.47, 0.51, 0.27),
        (0.62, 0.57, 0.34),
        (0.68, 0.61, 0.38),
        (0.55, 0.47, 0.32),
        (0.45, 0.38, 0.27),
        (0.37, 0.46, 0.25),
        (0.32, 0.43, 0.23),
    ]
)
_HEDGE = np.array((0.17, 0.25, 0.12))
_ROAD = np.array((0.62, 0.59, 0.53))


def cloud_noise(size: int, roughness: float, seed: int, longest: float = 4.0) -> np.ndarray:
    """Soft random blobs. Every value from 0 to 1 is equally common, and edges join up.

    `longest` limits blob size: about 1/longest of the picture.
    """
    white = np.random.default_rng(seed).standard_normal((size, size))
    fx = np.fft.rfftfreq(size) * size
    fy = np.fft.fftfreq(size) * size
    frequency = np.hypot(*np.meshgrid(fx, fy))
    strength = np.maximum(frequency, longest) ** -roughness
    strength[0, 0] = 0.0
    blobs = np.fft.irfft2(np.fft.rfft2(white) * strength, s=(size, size))
    order = np.empty(size * size)
    order[np.argsort(blobs, axis=None)] = np.linspace(0.0, 1.0, size * size)
    return order.reshape(size, size)


def _split_block(rng, x0, y0, x1, y1, smallest):
    """Cut a rectangle in two, again and again, until the pieces are field-sized."""
    width, height = x1 - x0, y1 - y0
    longer = max(width, height)
    if longer < 2 * smallest or (longer < 4 * smallest and rng.random() < 0.25):
        yield x0, y0, x1, y1
        return
    cut = rng.uniform(0.35, 0.65)
    if width >= height:
        middle = x0 + int(width * cut)
        parts = [(x0, y0, middle, y1), (middle, y0, x1, y1)]
    else:
        middle = y0 + int(height * cut)
        parts = [(x0, y0, x1, middle), (x0, middle, x1, y1)]
    for part in parts:
        yield from _split_block(rng, *part, smallest)


def field_pixels(size: int, seed: int) -> np.ndarray:
    """Farmland from above. Channels: red, green, blue, and where trees grow."""
    rng = np.random.default_rng(seed)
    picture = np.zeros((size, size, 4), dtype=np.float32)
    metres = FIELD_TILE_M / size
    row_y, row_x = np.mgrid[0:size, 0:size].astype(np.float32) * metres

    blocks = 6
    edges = np.linspace(0, size, blocks + 1).astype(int)
    edges[1:-1] += rng.integers(-size // 40, size // 40, blocks - 1)
    for by in range(blocks):
        for bx in range(blocks):
            block = (edges[bx], edges[by], edges[bx + 1], edges[by + 1])
            for x0, y0, x1, y1 in _split_block(rng, *block, smallest=int(130 / metres)):
                part = np.s_[y0:y1, x0:x1]
                colour = _CROPS[rng.integers(len(_CROPS))] * rng.uniform(0.9, 1.08)
                angle = rng.choice([0.0, np.pi / 2])
                rows = np.sin(
                    (row_x[part] * np.cos(angle) + row_y[part] * np.sin(angle)) * 2 * np.pi / 32
                )
                picture[part][..., :3] = colour * (1 + 0.035 * rows[..., None])
                hedge = max(1, round(5 / metres))
                if rng.random() < 0.55:
                    picture[y0 : y0 + hedge, x0:x1] = (*_HEDGE, 1.0)
                if rng.random() < 0.55:
                    picture[y0:y1, x0 : x0 + hedge] = (*_HEDGE, 1.0)
                if rng.random() < 0.05:
                    picture[part] = (*_HEDGE * rng.uniform(1.0, 1.2), 1.0)  # a small wood
    road = max(1, round(8 / metres))
    for edge in edges[:-1]:
        picture[edge : edge + road, :] = (*_ROAD, 0.0)
        picture[:, edge : edge + road] = (*_ROAD, 0.0)

    # Bend the straight lines a little, so that it looks less like graph paper.
    pixels = np.arange(size)
    bend_x = (cloud_noise(size, 2.6, seed + 1, 3.0) - 0.5) * 420 / metres
    bend_y = (cloud_noise(size, 2.6, seed + 2, 3.0) - 0.5) * 420 / metres
    from_x = (pixels[None, :] + np.rint(bend_x).astype(int)) % size
    from_y = (pixels[:, None] + np.rint(bend_y).astype(int)) % size
    picture = picture[from_y, from_x]
    picture[..., :3] *= (0.92 + 0.16 * cloud_noise(size, 1.2, seed + 3))[..., None]
    return picture


def noise_pixels(size: int, roughness: float, seed: int) -> np.ndarray:
    """Four unrelated noise pictures, one in each channel."""
    return np.stack([cloud_noise(size, roughness, seed + i) for i in range(4)], axis=-1)


def make_texture(name: str, pixels: np.ndarray, sharpness: int) -> Texture:
    size = pixels.shape[0]
    texture = Texture(name)
    texture.setup2dTexture(size, size, Texture.T_unsigned_byte, Texture.F_rgba8)
    # Panda3D stores blue first, then green, red and alpha.
    data = (np.clip(pixels[..., [2, 1, 0, 3]], 0, 1) * 255 + 0.5).astype(np.uint8)
    texture.setRamImage(data.tobytes())
    texture.setWrapU(SamplerState.WM_repeat)
    texture.setWrapV(SamplerState.WM_repeat)
    # Mipmaps: smaller copies used far away, which stops distant ground from sparkling.
    texture.setMinfilter(SamplerState.FT_linear_mipmap_linear)
    texture.setMagfilter(SamplerState.FT_linear)
    texture.setAnisotropicDegree(sharpness)
    return texture
