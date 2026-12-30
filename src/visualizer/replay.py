"""Turn-by-turn state reconstruction for visualizers."""

from dataclasses import dataclass

from src.models import Connection, Drone, Graph


@dataclass(frozen=True)
class TransitState:
    """Snapshot of a single drone currently crossing a restricted link.

    Attributes:
        drone_id: 1-based drone identifier.
        origin_zone: Zone name where the drone departed.
        destination_zone: Target restricted zone name.
        connection_name: Name of the traversed connection.
    """

    drone_id: int
    origin_zone: str
    destination_zone: str
    connection_name: str


@dataclass(frozen=True)
class TurnSnapshot:
    """Complete simulation state at the end of a given turn.

    Attributes:
        turn: 0-based turn number (0 represents initial deployment).
        moves: List of (drone_id, target_token) moves executed in this turn.
        zone_drones: Mapping of zone name to sorted drone IDs present there.
        in_transit: List of drones currently mid-flight on restricted links.
        delivered_count: Number of drones that have reached end_hub.
    """

    turn: int
    moves: list[tuple[int, str]]
    zone_drones: dict[str, list[int]]
    in_transit: list[TransitState]
    delivered_count: int


class ReplayBuilder:
    """Builds immutable TurnSnapshot frames from a validated schedule."""

    def __init__(self, graph: Graph) -> None:
        """Initialize the builder for a given Graph."""
        self._graph: Graph = graph
        self._conn_by_name: dict[str, Connection] = {
            conn.name: conn for conn in graph.connections
        }

    def build(
        self,
        total_turns: int,
        moves_by_turn: dict[int, list[tuple[int, str]]],
    ) -> list[TurnSnapshot]:
        """Reconstruct state snapshots from turn 0 through total_turns.

        Args:
            total_turns: Total number of simulation turns.
            moves_by_turn: Mapping of 1-based turn index to move tuples.

        Returns:
            Ordered list of TurnSnapshot objects starting at turn 0.
        """
        start_name = self._graph.start_zone.name
        end_name = self._graph.end_zone.name
        drones: dict[int, Drone] = {
            drone_id: Drone(drone_id=drone_id, current_zone=start_name)
            for drone_id in range(1, self._graph.nb_drones + 1)
        }

        snapshots: list[TurnSnapshot] = [
            self._capture_snapshot(0, [], drones)
        ]

        for turn in range(1, total_turns + 1):
            turn_moves = moves_by_turn.get(turn, [])
            for drone_id, token in turn_moves:
                drone = drones[drone_id]
                if drone.is_in_transit:
                    drone.current_zone = token
                    drone.in_transit_connection = None
                    drone.transit_destination = None
                    if token == end_name:
                        drone.delivered = True
                elif self._graph.has_zone(token):
                    drone.current_zone = token
                    if token == end_name:
                        drone.delivered = True
                else:
                    conn = self._conn_by_name[token]
                    dest = conn.other_end(drone.current_zone)
                    drone.in_transit_connection = conn.name
                    drone.transit_destination = dest

            snapshots.append(self._capture_snapshot(turn, turn_moves, drones))

        return snapshots

    def _capture_snapshot(
        self,
        turn: int,
        moves: list[tuple[int, str]],
        drones: dict[int, Drone],
    ) -> TurnSnapshot:
        """Create an immutable TurnSnapshot from current drone objects."""
        zone_drones: dict[str, list[int]] = {
            name: [] for name in self._graph.zones
        }
        in_transit: list[TransitState] = []
        delivered_count = 0

        for drone_id in sorted(drones):
            drone = drones[drone_id]
            if drone.delivered:
                delivered_count += 1
            if drone.is_in_transit:
                assert drone.in_transit_connection is not None
                assert drone.transit_destination is not None
                in_transit.append(
                    TransitState(
                        drone_id=drone.drone_id,
                        origin_zone=drone.current_zone,
                        destination_zone=drone.transit_destination,
                        connection_name=drone.in_transit_connection,
                    )
                )
            else:
                zone_drones[drone.current_zone].append(drone.drone_id)

        return TurnSnapshot(
            turn=turn,
            moves=list(moves),
            zone_drones=zone_drones,
            in_transit=in_transit,
            delivered_count=delivered_count,
        )
