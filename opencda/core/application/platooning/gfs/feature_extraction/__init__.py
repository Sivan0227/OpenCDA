"""Feature extraction entry points for GFS."""

from .extractor import GFSFeatureExtractor
from .snapshot import GFSEventSnapshot

__all__ = ["GFSEventSnapshot", "GFSFeatureExtractor"]
