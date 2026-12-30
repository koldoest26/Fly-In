"""Drone model tracking an individual drone's simulation state."""

from dataclasses import dataclass


@dataclass
class Drone:
    """Mutable state of a single drone during simulation.

    Attributes:
        drone_id: 1-based unique identifier of the drone.
        current_zone: Name of the zone currently occupied (or origin if
            in transit toward a restricted zone).
        in_transit_connection: Connection name if mid-flight to a restricted
            zone, otherwise None.
        transit_destination: Target restricted zone name if in transit,
            otherwise None.
        delivered: Whether the drone has reached the end hub.
    """

    drone_id: int
    current_zone: str
    in_transit_connection: str | None = None
    transit_destination: str | None = None
    delivered: bool = False

    @property
    def label(self) -> str:
        """Return the formatted drone label (e.g., 'D1')."""
        return f"D{self.drone_id}"

    @property
    def is_in_transit(self) -> bool:
        """Return True if the drone is currently crossing a restricted link."""
        return self.in_transit_connection is not None
