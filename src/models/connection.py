"""Connection model representing a bidirectional edge between two zones."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Connection:
    """Immutable representation of a bidirectional link between two zones.

    Attributes:
        zone_a: First zone name as declared in the map file.
        zone_b: Second zone name as declared in the map file.
        max_link_capacity: Maximum drones traversing this link at once.
    """

    zone_a: str
    zone_b: str
    max_link_capacity: int = 1

    @property
    def name(self) -> str:
        """Return the connection identifier in '<zone_a>-<zone_b>' format."""
        return f"{self.zone_a}-{self.zone_b}"

    @property
    def canonical_key(self) -> tuple[str, str]:
        """Return an order-independent key for duplicate detection."""
        if self.zone_a <= self.zone_b:
            return (self.zone_a, self.zone_b)
        return (self.zone_b, self.zone_a)

    def other_end(self, zone_name: str) -> str:
        """Return the zone at the opposite end of this connection.

        Args:
            zone_name: Name of one endpoint zone.

        Returns:
            Name of the opposite endpoint zone.

        Raises:
            ValueError: If zone_name is not an endpoint of this connection.
        """
        if zone_name == self.zone_a:
            return self.zone_b
        if zone_name == self.zone_b:
            return self.zone_a
        raise ValueError(
            f"Zone '{zone_name}' is not part of connection '{self.name}'."
        )
