"""Time-expanded network solver finding turn-optimal drone routes."""

from dataclasses import dataclass
import heapq
import math

from src.exceptions import UnsolvableMapError
from src.models import Connection, Graph, Zone, ZoneType
from src.solver.flow_network import DinicNetwork, FlowEdge

_INF: int = 10**18
_PRIORITY_WEIGHT: int = 100
_NORMAL_WEIGHT: int = 101
_RESTRICTED_WEIGHT: int = 203


@dataclass(frozen=True)
class _EdgeMeta:
    """Metadata linking a flow edge back to a domain action."""

    kind: str
    origin: str
    target: str
    connection: Connection | None
    start_turn: int
    duration: int


@dataclass
class _LayerState:
    """Mutable state shared while expanding time layers of a flow network."""

    network: DinicNetwork
    source: int
    sink: int
    in_nodes: dict[tuple[str, int], int]
    out_nodes: dict[tuple[str, int], int]
    edge_meta: dict[int, _EdgeMeta]
    conn_arcs: dict[
        tuple[tuple[str, str], int], list[tuple[FlowEdge, str, str]]
    ]
    accessible_zones: list[Zone]
    ordered_arcs: list[tuple[str, str, Connection]]
    dist_from_start: dict[str, int]
    forbidden: set[tuple[str, str, int]]


@dataclass(frozen=True)
class DroneSchedule:
    """Complete turn-by-turn schedule for all drones in a map.

    Attributes:
        total_turns: Total number of simulation turns required.
        moves_by_turn: Mapping of 1-based turn index to list of
            (drone_id, destination_token) pairs.
    """

    total_turns: int
    moves_by_turn: dict[int, list[tuple[int, str]]]


class TimeExpandedSolver:
    """Finds the minimum-turn conflict-free schedule via a time-expanded
    Dinic maximum-flow formulation with priority-ordered adjacency.
    """

    def __init__(self, graph: Graph) -> None:
        """Initialize the solver for a parsed and validated Graph.

        Args:
            graph: Validated Graph instance.
        """
        self._graph: Graph = graph

    def solve(self) -> DroneSchedule:
        """Compute an optimal turn-by-turn schedule for all drones.

        Returns:
            DroneSchedule with minimum total turns.

        Raises:
            UnsolvableMapError: If no valid schedule can route all drones.
        """
        dist_start = self._distances_from_start()
        end_name = self._graph.end_zone.name
        if end_name not in dist_start:
            raise UnsolvableMapError(
                f"No valid path connects '{self._graph.start_zone.name}' "
                f"to '{end_name}'."
            )

        min_turns = dist_start[end_name]
        dist_end = self._weighted_distances_to_end()
        static_throughput = self._static_max_throughput()
        lower_bound = (
            min_turns
            + math.ceil(self._graph.nb_drones / max(static_throughput, 1))
            - 1
        )
        ordered_arcs = self._build_priority_ordered_arcs(dist_end)
        accessible_zones = [
            z
            for z in self._graph.zones.values()
            if z.is_accessible and z.name in dist_start and z.name in dist_end
        ]

        forbidden: set[tuple[str, str, int]] = set()
        while True:
            schedule, conflict = self._solve_with_forbidden(
                lower_bound,
                accessible_zones,
                ordered_arcs,
                dist_start,
                forbidden,
            )
            if conflict is None:
                return schedule
            forbidden.add(conflict)

    def _solve_with_forbidden(
        self,
        lower_bound: int,
        accessible_zones: list[Zone],
        ordered_arcs: list[tuple[str, str, Connection]],
        dist_start: dict[str, int],
        forbidden: set[tuple[str, str, int]],
    ) -> tuple[DroneSchedule, tuple[str, str, int] | None]:
        """Expand time layers incrementally until all drones are routed."""
        network = DinicNetwork()
        source = network.add_node()
        sink = network.add_node()
        start_name = self._graph.start_zone.name
        nb_drones = self._graph.nb_drones

        start_zero = network.add_node()
        network.add_edge(source, start_zero, nb_drones)

        state = _LayerState(
            network=network,
            source=source,
            sink=sink,
            in_nodes={},
            out_nodes={(start_name, 0): start_zero},
            edge_meta={},
            conn_arcs={},
            accessible_zones=accessible_zones,
            ordered_arcs=ordered_arcs,
            dist_from_start=dist_start,
            forbidden=forbidden,
        )

        max_horizon = (
            lower_bound + 2 * nb_drones + len(accessible_zones) + 20
        )
        total_flow = 0

        for horizon in range(1, max_horizon + 1):
            self._add_layer(state, horizon)
            if horizon < lower_bound:
                continue

            total_flow += network.push_flow(
                source, sink, nb_drones - total_flow
            )
            if total_flow == nb_drones:
                conflict = self._find_bidirectional_conflict(state.conn_arcs)
                if conflict is not None:
                    return DroneSchedule(horizon, {}), conflict
                schedule = self._extract_schedule(
                    network, source, sink, state.edge_meta, horizon
                )
                return schedule, None

        raise UnsolvableMapError(
            "Unable to route all drones within maximum turn horizon."
        )

    def _add_layer(self, state: _LayerState, turn: int) -> None:
        """Append all reachable zone, move, and wait arcs for a single turn.

        Args:
            state: Shared incremental network construction state.
            turn: 1-based simulation turn being added.
        """
        network = state.network
        start_name = self._graph.start_zone.name
        end_name = self._graph.end_zone.name
        nb_drones = self._graph.nb_drones

        for zone in state.accessible_zones:
            if turn < state.dist_from_start[zone.name]:
                continue
            if zone.name == start_name:
                z_out = network.add_node()
                state.out_nodes[(start_name, turn)] = z_out
                network.add_edge(state.source, z_out, nb_drones)
                continue

            z_in = network.add_node()
            state.in_nodes[(zone.name, turn)] = z_in
            if zone.name == end_name:
                edge = network.add_edge(z_in, state.sink, nb_drones)
                state.edge_meta[id(edge)] = _EdgeMeta(
                    kind="sink",
                    origin=end_name,
                    target=end_name,
                    connection=None,
                    start_turn=turn,
                    duration=0,
                )
            else:
                z_out = network.add_node()
                state.out_nodes[(zone.name, turn)] = z_out
                cap = zone.effective_capacity(nb_drones)
                edge = network.add_edge(z_in, z_out, cap)
                state.edge_meta[id(edge)] = _EdgeMeta(
                    kind="node",
                    origin=zone.name,
                    target=zone.name,
                    connection=None,
                    start_turn=turn,
                    duration=0,
                )

        for origin_name, target_name, conn in state.ordered_arcs:
            if (target_name, turn) not in state.in_nodes:
                continue
            target_zone = self._graph.get_zone(target_name)
            duration = target_zone.movement_cost
            depart_t = turn - duration
            if depart_t < 0:
                continue
            if (origin_name, target_name, depart_t) in state.forbidden:
                continue
            orig_out = state.out_nodes.get((origin_name, depart_t))
            if orig_out is None:
                continue
            targ_in = state.in_nodes[(target_name, turn)]
            link_cap = conn.max_link_capacity
            arc_key = (conn.canonical_key, depart_t)

            if duration == 1:
                edge = network.add_edge(orig_out, targ_in, link_cap)
                state.edge_meta[id(edge)] = _EdgeMeta(
                    kind="move",
                    origin=origin_name,
                    target=target_name,
                    connection=conn,
                    start_turn=depart_t,
                    duration=1,
                )
                state.conn_arcs.setdefault(arc_key, []).append(
                    (edge, origin_name, target_name)
                )
            else:
                tr_in = network.add_node()
                tr_out = network.add_node()
                e_enter = network.add_edge(orig_out, tr_in, link_cap)
                e_hold = network.add_edge(tr_in, tr_out, link_cap)
                e_arrive = network.add_edge(tr_out, targ_in, link_cap)
                state.edge_meta[id(e_enter)] = _EdgeMeta(
                    kind="move",
                    origin=origin_name,
                    target=target_name,
                    connection=conn,
                    start_turn=depart_t,
                    duration=2,
                )
                transit_meta = _EdgeMeta(
                    kind="transit",
                    origin=origin_name,
                    target=target_name,
                    connection=conn,
                    start_turn=depart_t,
                    duration=0,
                )
                state.edge_meta[id(e_hold)] = transit_meta
                state.edge_meta[id(e_arrive)] = transit_meta
                state.conn_arcs.setdefault(arc_key, []).append(
                    (e_enter, origin_name, target_name)
                )

        for zone in state.accessible_zones:
            if zone.name in (start_name, end_name):
                continue
            curr_in = state.in_nodes.get((zone.name, turn))
            prev_out = state.out_nodes.get((zone.name, turn - 1))
            if curr_in is None or prev_out is None:
                continue
            cap = zone.effective_capacity(nb_drones)
            edge = network.add_edge(prev_out, curr_in, cap)
            state.edge_meta[id(edge)] = _EdgeMeta(
                kind="wait",
                origin=zone.name,
                target=zone.name,
                connection=None,
                start_turn=turn - 1,
                duration=1,
            )

    def _find_bidirectional_conflict(
        self,
        conn_arcs: dict[
            tuple[tuple[str, str], int], list[tuple[FlowEdge, str, str]]
        ],
    ) -> tuple[str, str, int] | None:
        """Detect if opposite-direction flows exceed a connection's limit."""
        for (canon_key, depart_t), entries in conn_arcs.items():
            conn = self._graph.get_connection(canon_key[0], canon_key[1])
            if conn is None:
                continue
            used = sum(edge.flow for edge, _, _ in entries if edge.flow > 0)
            if used > conn.max_link_capacity:
                for edge, orig, targ in entries:
                    if edge.flow > 0:
                        targ_zone = self._graph.get_zone(targ)
                        if targ_zone.zone_type != ZoneType.RESTRICTED:
                            return (orig, targ, depart_t)
                _, orig, targ = entries[0]
                return (orig, targ, depart_t)
        return None

    def _extract_schedule(
        self,
        network: DinicNetwork,
        source: int,
        sink: int,
        edge_meta: dict[int, _EdgeMeta],
        total_turns: int,
    ) -> DroneSchedule:
        """Decompose integer flow into per-drone turn-by-turn trajectories."""
        raw_paths: list[list[tuple[int, str]]] = []

        for _ in range(self._graph.nb_drones):
            moves: list[tuple[int, str]] = []
            curr = source
            while curr != sink:
                chosen: FlowEdge | None = None
                for edge in network.get_edges(curr):
                    if edge.is_forward and edge.flow > 0:
                        chosen = edge
                        break

                if chosen is None:
                    raise UnsolvableMapError(
                        "Flow decomposition failed unexpectedly."
                    )

                chosen.flow -= 1
                meta = edge_meta.get(id(chosen))
                if meta is not None and meta.kind == "move":
                    if meta.duration == 1:
                        moves.append((meta.start_turn + 1, meta.target))
                    else:
                        assert meta.connection is not None
                        moves.append(
                            (meta.start_turn + 1, meta.connection.name)
                        )
                        moves.append((meta.start_turn + 2, meta.target))
                curr = chosen.to

            raw_paths.append(moves)

        raw_paths.sort(key=lambda path: (path[0][0] if path else 0, len(path)))

        moves_by_turn: dict[int, list[tuple[int, str]]] = {
            turn: [] for turn in range(1, total_turns + 1)
        }
        for drone_id, path in enumerate(raw_paths, start=1):
            for turn_idx, token in path:
                moves_by_turn[turn_idx].append((drone_id, token))

        for turn_idx in moves_by_turn:
            moves_by_turn[turn_idx].sort(key=lambda item: item[0])

        return DroneSchedule(
            total_turns=total_turns,
            moves_by_turn=moves_by_turn,
        )

    def _distances_from_start(self) -> dict[str, int]:
        """Compute minimum arrival turn from start_hub to every zone."""
        start_name = self._graph.start_zone.name
        dist: dict[str, int] = {start_name: 0}
        heap: list[tuple[int, str]] = [(0, start_name)]

        while heap:
            cost, current = heapq.heappop(heap)
            if cost > dist.get(current, _INF):
                continue
            for neighbor, _ in self._graph.get_neighbors(current):
                next_cost = cost + neighbor.movement_cost
                if next_cost < dist.get(neighbor.name, _INF):
                    dist[neighbor.name] = next_cost
                    heapq.heappush(heap, (next_cost, neighbor.name))

        return dist

    def _weighted_distances_to_end(self) -> dict[str, int]:
        """Compute backward priority-weighted distances to end_hub."""
        end_name = self._graph.end_zone.name
        dist: dict[str, int] = {end_name: 0}
        heap: list[tuple[int, str]] = [(0, end_name)]

        while heap:
            cost, current = heapq.heappop(heap)
            if cost > dist.get(current, _INF):
                continue
            step_weight = self._zone_weight(
                self._graph.get_zone(current).zone_type
            )
            for neighbor, _ in self._graph.get_neighbors(current):
                next_cost = cost + step_weight
                if next_cost < dist.get(neighbor.name, _INF):
                    dist[neighbor.name] = next_cost
                    heapq.heappush(heap, (next_cost, neighbor.name))

        return dist

    def _static_max_throughput(self) -> int:
        """Compute maximum per-turn throughput via static max-flow."""
        static_net = DinicNetwork()
        nb_drones = self._graph.nb_drones
        in_map: dict[str, int] = {}
        out_map: dict[str, int] = {}

        for zone in self._graph.zones.values():
            if not zone.is_accessible:
                continue
            in_map[zone.name] = static_net.add_node()
            out_map[zone.name] = static_net.add_node()
            static_net.add_edge(
                in_map[zone.name],
                out_map[zone.name],
                zone.effective_capacity(nb_drones),
            )

        for conn in self._graph.connections:
            if conn.zone_a in in_map and conn.zone_b in in_map:
                static_net.add_edge(
                    out_map[conn.zone_a],
                    in_map[conn.zone_b],
                    conn.max_link_capacity,
                )
                static_net.add_edge(
                    out_map[conn.zone_b],
                    in_map[conn.zone_a],
                    conn.max_link_capacity,
                )

        start_out = out_map[self._graph.start_zone.name]
        end_in = in_map[self._graph.end_zone.name]
        return static_net.push_flow(start_out, end_in, nb_drones)

    def _build_priority_ordered_arcs(
        self, dist_end: dict[str, int]
    ) -> list[tuple[str, str, Connection]]:
        """Sort directed connection arcs so priority routes are tried first."""
        start_name = self._graph.start_zone.name
        end_name = self._graph.end_zone.name
        scored: list[tuple[int, str, str, Connection]] = []

        for conn in self._graph.connections:
            pairs = (
                (conn.zone_a, conn.zone_b),
                (conn.zone_b, conn.zone_a),
            )
            for origin_name, target_name in pairs:
                if origin_name == end_name or target_name == start_name:
                    continue
                orig_zone = self._graph.get_zone(origin_name)
                targ_zone = self._graph.get_zone(target_name)
                if not orig_zone.is_accessible or not targ_zone.is_accessible:
                    continue
                if target_name not in dist_end:
                    continue
                score = (
                    dist_end[target_name]
                    + self._zone_weight(targ_zone.zone_type)
                )
                scored.append((score, origin_name, target_name, conn))

        scored.sort(key=lambda item: item[0])
        return [(orig, targ, conn) for _, orig, targ, conn in scored]

    @staticmethod
    def _zone_weight(zone_type: ZoneType) -> int:
        """Return tie-breaking preference weight for entering a zone type."""
        if zone_type == ZoneType.PRIORITY:
            return _PRIORITY_WEIGHT
        if zone_type == ZoneType.RESTRICTED:
            return _RESTRICTED_WEIGHT
        return _NORMAL_WEIGHT
