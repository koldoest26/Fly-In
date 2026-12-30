"""Zone model representing a node in the drone routing network."""

from dataclasses import dataclass
from enum import Enum


class ZoneType(Enum):
    """Supported zone terrain types and their movement rules."""

    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"


class ZoneRole(Enum):
    """Structural role of a zone within the graph."""

    START = "start_hub"
    END = "end_hub"
    HUB = "hub"


@dataclass(frozen=True)
class Zone:
    """Immutable representation of a map zone (hub).

    Attributes:
        name: Unique identifier for the zone (no spaces or dashes).
        x: Horizontal integer coordinate.
        y: Vertical integer coordinate.
        role: Role of the zone (start, end, or regular hub).
        zone_type: Movement classification (normal, blocked, etc.).
        color: Optional visual color label.
        max_drones: Maximum simultaneous drones allowed (ignored on start/end).
    """

    name: str
    x: int
    y: int
    role: ZoneRole = ZoneRole.HUB
    zone_type: ZoneType = ZoneType.NORMAL
    color: str | None = None
    max_drones: int = 1

    @property
    def is_unlimited(self) -> bool:
        """Return True if the zone has unlimited drone capacity."""
        return self.role in (ZoneRole.START, ZoneRole.END)

    @property
    def is_accessible(self) -> bool:
        """Return True if drones are allowed to enter this zone."""
        return self.zone_type != ZoneType.BLOCKED

    @property
    def movement_cost(self) -> int:
        """Return the number of turns required to enter this zone.

        Raises:
            ValueError: If called on a blocked zone.
        """
        if self.zone_type == ZoneType.BLOCKED:
            raise ValueError(f"Zone '{self.name}' is blocked.")
        if self.zone_type == ZoneType.RESTRICTED:
            return 2
        return 1

    def effective_capacity(self, total_drones: int) -> int:
        """Return the usable capacity for a given fleet size.

        Args:
            total_drones: Total number of drones in the simulation.

        Returns:
            Maximum drones that may occupy this zone simultaneously.
        """
        if self.is_unlimited:
            return total_drones
        return self.max_drones
