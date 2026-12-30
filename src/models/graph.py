"""Graph model storing zones, connections, and connectivity checks."""

from collections import deque

from src.models.connection import Connection
from src.models.zone import Zone, ZoneRole


class Graph:
    """Custom object-oriented graph representing the drone zone network."""

    def __init__(self, nb_drones: int) -> None:
        """Initialize an empty graph for a given fleet size.

        Args:
            nb_drones: Total number of drones to route.

        Raises:
            ValueError: If nb_drones is not a positive integer.
        """
        if nb_drones <= 0:
            raise ValueError("nb_drones must be a positive integer.")
        self._nb_drones: int = nb_drones
        self._zones: dict[str, Zone] = {}
        self._connections: list[Connection] = []
        self._connection_map: dict[tuple[str, str], Connection] = {}
        self._adjacency: dict[str, list[Connection]] = {}
        self._start_zone: Zone | None = None
        self._end_zone: Zone | None = None

    @property
    def nb_drones(self) -> int:
        """Return the total number of drones in the map."""
        return self._nb_drones

    @property
    def zones(self) -> dict[str, Zone]:
        """Return a shallow copy of the zones mapping."""
        return dict(self._zones)

    @property
    def connections(self) -> list[Connection]:
        """Return a shallow copy of all connections."""
        return list(self._connections)

    @property
    def start_zone(self) -> Zone:
        """Return the unique start zone.

        Raises:
            ValueError: If no start zone has been registered.
        """
        if self._start_zone is None:
            raise ValueError("Graph has no start_hub defined.")
        return self._start_zone

    @property
    def end_zone(self) -> Zone:
        """Return the unique end zone.

        Raises:
            ValueError: If no end zone has been registered.
        """
        if self._end_zone is None:
            raise ValueError("Graph has no end_hub defined.")
        return self._end_zone

    def has_start_zone(self) -> bool:
        """Return True if a start zone has already been added."""
        return self._start_zone is not None

    def has_end_zone(self) -> bool:
        """Return True if an end zone has already been added."""
        return self._end_zone is not None

    def has_zone(self, name: str) -> bool:
        """Return True if a zone with the given name exists."""
        return name in self._zones

    def get_zone(self, name: str) -> Zone:
        """Return the Zone object for the given name.

        Args:
            name: Name of the zone to retrieve.

        Raises:
            KeyError: If the zone does not exist.
        """
        return self._zones[name]

    def add_zone(self, zone: Zone) -> None:
        """Register a zone in the graph.

        Args:
            zone: Zone instance to add.

        Raises:
            ValueError: If the zone name or start/end role is duplicated.
        """
        if zone.name in self._zones:
            raise ValueError(f"Duplicate zone name '{zone.name}'.")
        if zone.role == ZoneRole.START:
            if self._start_zone is not None:
                raise ValueError("Multiple start_hub zones are not allowed.")
            self._start_zone = zone
        elif zone.role == ZoneRole.END:
            if self._end_zone is not None:
                raise ValueError("Multiple end_hub zones are not allowed.")
            self._end_zone = zone

        self._zones[zone.name] = zone
        self._adjacency[zone.name] = []

    def has_connection(self, zone_a: str, zone_b: str) -> bool:
        """Return True if a connection already links zone_a and zone_b."""
        key = (zone_a, zone_b) if zone_a <= zone_b else (zone_b, zone_a)
        return key in self._connection_map

    def get_connection(self, zone_a: str, zone_b: str) -> Connection | None:
        """Return the Connection between zone_a and zone_b, or None."""
        key = (zone_a, zone_b) if zone_a <= zone_b else (zone_b, zone_a)
        return self._connection_map.get(key)

    def add_connection(self, connection: Connection) -> None:
        """Register a bidirectional connection between two existing zones.

        Args:
            connection: Connection instance to add.

        Raises:
            ValueError: If endpoints are missing, identical, or duplicated.
        """
        if connection.zone_a == connection.zone_b:
            raise ValueError(
                f"Self-loop connection '{connection.name}' is not allowed."
            )
        if connection.zone_a not in self._zones:
            raise ValueError(
                f"Undefined zone '{connection.zone_a}' in connection."
            )
        if connection.zone_b not in self._zones:
            raise ValueError(
                f"Undefined zone '{connection.zone_b}' in connection."
            )
        key = connection.canonical_key
        if key in self._connection_map:
            raise ValueError(
                f"Duplicate connection between "
                f"'{connection.zone_a}' and '{connection.zone_b}'."
            )

        self._connections.append(connection)
        self._connection_map[key] = connection
        self._adjacency[connection.zone_a].append(connection)
        self._adjacency[connection.zone_b].append(connection)

    def get_neighbors(self, zone_name: str) -> list[tuple[Zone, Connection]]:
        """Return accessible neighboring zones and their connecting edges.

        Args:
            zone_name: Origin zone name.

        Returns:
            List of (neighbor_zone, connection) pairs for non-blocked targets.
        """
        neighbors: list[tuple[Zone, Connection]] = []
        for conn in self._adjacency.get(zone_name, []):
            other_name = conn.other_end(zone_name)
            other_zone = self._zones[other_name]
            if other_zone.is_accessible:
                neighbors.append((other_zone, conn))
        return neighbors

    def is_reachable(self) -> bool:
        """Check whether any valid path exists from start_hub to end_hub.

        Uses breadth-first search while ignoring blocked zones.

        Returns:
            True if end_hub is reachable from start_hub, False otherwise.
        """
        if self._start_zone is None or self._end_zone is None:
            return False
        if not self._start_zone.is_accessible:
            return False
        if not self._end_zone.is_accessible:
            return False

        visited: set[str] = {self._start_zone.name}
        queue: deque[str] = deque([self._start_zone.name])

        while queue:
            current = queue.popleft()
            if current == self._end_zone.name:
                return True
            for neighbor, _ in self.get_neighbors(current):
                if neighbor.name not in visited:
                    visited.add(neighbor.name)
                    queue.append(neighbor.name)

        return False
