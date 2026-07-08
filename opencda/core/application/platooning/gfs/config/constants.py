"""Constants shared by the GFS runtime and training pipeline."""

from dataclasses import dataclass


GFS_FEATURE_NAMES = ("R_lon", "H_risk", "C_lon", "G_cap")
GFS_LEGACY_FEATURE_ALIASES = {"C_space": "C_lon"}


@dataclass(frozen=True)
class GFSOutputRange:
    """Event-level acceptable deceleration range required by the project."""

    minimum: float = 1.0
    maximum: float = 9.0
