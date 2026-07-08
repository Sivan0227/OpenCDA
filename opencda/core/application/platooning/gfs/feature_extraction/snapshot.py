"""Data containers for event-level GFS inputs."""

from dataclasses import dataclass, field
from typing import Dict, List, Optional


@dataclass
class GFSEventSnapshot:
    """Stores the raw state and derived features captured at event time."""

    event_id: str
    trigger_tick: int
    ttc: Optional[float] = None
    raw_vehicle_states: List[Dict[str, float]] = field(default_factory=list)
    features: Dict[str, float] = field(default_factory=dict)
    output_threshold: Optional[float] = None
