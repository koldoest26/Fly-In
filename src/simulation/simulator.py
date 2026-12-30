"""Simulation engine and independent turn-by-turn constraint validator."""

from dataclasses import dataclass

from src.exceptions import SimulationError
from src.models import Connection, Drone, Graph, ZoneType
from src.solver import DroneSchedule


@dataclass(frozen=True)
class SimulationResult:
    """Validated simulation output ready for terminal display or visualizer.

    Attributes:
        total_turns: Total simulation turns executed.
        turn_lines: Output lines formatted as 'D<ID>-<target> ...'.
        schedule: Underlying DroneSchedule produced by the solver.
    """

    total_turns: int
    turn_lines: list[str]
    schedule: DroneSchedule


class SimulationValidator:
    """Independently verifies that a DroneSchedule obeys every game rule."""

    def __init__(self, graph: Graph) -> None:
        """Initialize the validator for a given Graph.

        Args:
            graph: Validated Graph instance.
        """
        self._graph: Graph = graph
        self._conn_by_name: dict[str, Connection] = {
            conn.name: conn for conn in graph.connections
        }

    def validate(self, schedule: DroneSchedule) -> None:
        """Replay a schedule turn by turn and raise on any rule violation.

        Args:
            schedule: Schedule to verify.

        Raises:
            SimulationError: If any movement, transit, or capacity rule fails.
        """
        start_name = self._graph.start_zone.name
        end_name = self._graph.end_zone.name
        drones: dict[int, Drone] = {
            drone_id: Drone(drone_id=drone_id, current_zone=start_name)
            for drone_id in range(1, self._graph.nb_drones + 1)
        }

        for turn in range(1, schedule.total_turns + 1):
            turn_moves = schedule.moves_by_turn.get(turn, [])
            moved_ids: set[int] = set()
            conn_usage: dict[tuple[str, str], int] = {}

            for drone_id, token in turn_moves:
                if drone_id not in drones:
                    raise SimulationError(
                        f"Turn {turn}: unknown drone ID D{drone_id}."
                    )
                if drone_id in moved_ids:
                    raise SimulationError(
                        f"Turn {turn}: D{drone_id} moved more than once."
                    )
                moved_ids.add(drone_id)

                drone = drones[drone_id]
                if drone.delivered:
                    raise SimulationError(
                        f"Turn {turn}: delivered drone D{drone_id} moved."
                    )

                if drone.is_in_transit:
                    if token != drone.transit_destination:
                        raise SimulationError(
                            f"Turn {turn}: D{drone_id} in transit must arrive "
                            f"at '{drone.transit_destination}', got '{token}'."
                        )
                    drone.current_zone = token
                    drone.in_transit_connection = None
                    drone.transit_destination = None
                    if token == end_name:
                        drone.delivered = True
                    continue

                self._apply_zone_departure(
                    turn, drone, token, end_name, conn_usage
                )

            for drone in drones.values():
                if drone.is_in_transit and drone.drone_id not in moved_ids:
                    raise SimulationError(
                        f"Turn {turn}: D{drone.drone_id} waited on restricted "
                        f"connection '{drone.in_transit_connection}'."
                    )

            for canon_key, count in conn_usage.items():
                conn = self._graph.get_connection(canon_key[0], canon_key[1])
                if conn is None or count > conn.max_link_capacity:
                    limit = conn.max_link_capacity if conn else 0
                    raise SimulationError(
                        f"Turn {turn}: connection {canon_key[0]}-"
                        f"{canon_key[1]} exceeded capacity ({count}/{limit})."
                    )

            occupancy: dict[str, int] = {}
            for drone in drones.values():
                if drone.delivered or drone.is_in_transit:
                    continue
                occupancy[drone.current_zone] = (
                    occupancy.get(drone.current_zone, 0) + 1
                )

            for zone_name, count in occupancy.items():
                zone = self._graph.get_zone(zone_name)
                if not zone.is_unlimited and count > zone.max_drones:
                    raise SimulationError(
                        f"Turn {turn}: zone '{zone_name}' exceeded capacity "
                        f"({count}/{zone.max_drones})."
                    )

        undelivered = [
            drone.label for drone in drones.values() if not drone.delivered
        ]
        if undelivered:
            raise SimulationError(
                f"Simulation ended with undelivered drones: "
                f"{', '.join(undelivered)}."
            )

    def _apply_zone_departure(
        self,
        turn: int,
        drone: Drone,
        token: str,
        end_name: str,
        conn_usage: dict[tuple[str, str], int],
    ) -> None:
        """Validate and apply a move departing from a zone."""
        origin = drone.current_zone
        if self._graph.has_zone(token):
            target_zone = self._graph.get_zone(token)
            if not target_zone.is_accessible:
                raise SimulationError(
                    f"Turn {turn}: {drone.label} entered blocked zone "
                    f"'{token}'."
                )
            if target_zone.zone_type == ZoneType.RESTRICTED:
                raise SimulationError(
                    f"Turn {turn}: {drone.label} entered restricted zone "
                    f"'{token}' without spending a turn on its connection."
                )
            conn = self._graph.get_connection(origin, token)
            if conn is None:
                raise SimulationError(
                    f"Turn {turn}: no connection between '{origin}' and "
                    f"'{token}' for {drone.label}."
                )
            key = conn.canonical_key
            conn_usage[key] = conn_usage.get(key, 0) + 1
            drone.current_zone = token
            if token == end_name:
                drone.delivered = True
            return

        conn = self._conn_by_name.get(token)
        if conn is None:
            raise SimulationError(
                f"Turn {turn}: invalid target '{token}' for {drone.label}."
            )
        if origin not in (conn.zone_a, conn.zone_b):
            raise SimulationError(
                f"Turn {turn}: {drone.label} at '{origin}' cannot enter "
                f"connection '{token}'."
            )
        dest_name = conn.other_end(origin)
        dest_zone = self._graph.get_zone(dest_name)
        if dest_zone.zone_type != ZoneType.RESTRICTED:
            raise SimulationError(
                f"Turn {turn}: {drone.label} used transit token '{token}' "
                f"toward non-restricted zone '{dest_name}'."
            )

        key = conn.canonical_key
        conn_usage[key] = conn_usage.get(key, 0) + 1
        drone.in_transit_connection = conn.name
        drone.transit_destination = dest_name


class Simulator:
    """Formats and validates a DroneSchedule into a SimulationResult."""

    def __init__(self, graph: Graph) -> None:
        """Initialize the Simulator for a given Graph.

        Args:
            graph: Validated Graph instance.
        """
        self._graph: Graph = graph
        self._validator: SimulationValidator = SimulationValidator(graph)

    def run(self, schedule: DroneSchedule) -> SimulationResult:
        """Validate the schedule and build formatted turn output lines.

        Args:
            schedule: Computed DroneSchedule.

        Returns:
            Validated SimulationResult.

        Raises:
            SimulationError: If validation detects any constraint violation.
        """
        self._validator.validate(schedule)

        turn_lines: list[str] = []
        for turn in range(1, schedule.total_turns + 1):
            moves = schedule.moves_by_turn.get(turn, [])
            line = " ".join(
                f"D{drone_id}-{token}" for drone_id, token in moves)
            turn_lines.append(line)

        return SimulationResult(
            total_turns=schedule.total_turns,
            turn_lines=turn_lines,
            schedule=schedule,
        )
