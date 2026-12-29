"""What the quality setting in config/graphics.toml changes. All numbers are tuned."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Quality:
    ground_texture_px: int  # width of the farmland picture
    sharpness: int  # anisotropic filtering: keeps slanted ground crisp
    tree_distance_m: float  # trees and houses fade out here
    tree_spacing_m: float
    cloud_distance_m: float
    cloud_roundness: int  # 0 is a coarse ball, 1 a smoother one


QUALITIES = {
    "low": Quality(1024, 2, 1500.0, 36.0, 28000.0, 0),
    "medium": Quality(2048, 4, 3000.0, 24.0, 45000.0, 1),
    "high": Quality(2048, 16, 5000.0, 20.0, 65000.0, 1),
}
