"""Unit and integration test suite for the Fly-in project."""

from pathlib import Path

import pytest

from src.exceptions import ParseError, SimulationError, UnsolvableMapError
from src.parser import MapParser
from src.simulation import SimulationValidator, Simulator
from src.solver import DroneSchedule, TimeExpandedSolver

_EXPECTED_BENCHMARKS: list[tuple[str, int]] = [
    ("maps/easy/01_linear_path.txt", 4),
    ("maps/easy/02_simple_fork.txt", 4),
    ("maps/easy/03_basic_capacity.txt", 4),
    ("maps/medium/01_dead_end_trap.txt", 8),
    ("maps/medium/02_circular_loop.txt", 10),
    ("maps/medium/03_priority_puzzle.txt", 6),
    ("maps/hard/01_maze_nightmare.txt", 13),
    ("maps/hard/02_capacity_hell.txt", 16),
    ("maps/hard/03_ultimate_challenge.txt", 26),
    ("maps/challenger/01_the_impossible_dream.txt", 43),
]


def _solve_raw(raw_map: str) -> tuple[int, list[str]]:
    """Parse, solve, validate, and return (total_turns, turn_lines)."""
    graph = MapParser().parse_lines(raw_map.strip().splitlines())
    schedule = TimeExpandedSolver(graph).solve()
    result = Simulator(graph).run(schedule)
    return result.total_turns, result.turn_lines


class TestMapParserErrors:
    """Verify strict error detection and line reporting in MapParser."""

    @pytest.mark.parametrize(
        "raw_map",
        [
            "",
            "# Only comments\n",
            "nb_drones: 0\nstart_hub: s 0 0\nend_hub: e 1 0\n",
            "nb_drones: -3\nstart_hub: s 0 0\nend_hub: e 1 0\n",
            "start_hub: s 0 0\nnb_drones: 2\nend_hub: e 1 0\n",
            "nb_drones: 2\nnb_drones: 3\nstart_hub: s 0 0\nend_hub: e 1 0\n",
            "nb_drones: 2\nstart_hub: s 0 0\n",
            "nb_drones: 2\nend_hub: e 1 0\n",
            "nb_drones: 2\nstart_hub: s1 0 0\nstart_hub: s2 1 0\n"
            "end_hub: e 2 0\n",
            "nb_drones: 2\nstart_hub: bad-name 0 0\nend_hub: e 1 0\n",
            "nb_drones: 2\nstart_hub: s 0 0\nhub: s 1 1\nend_hub: e 2 0\n",
            "nb_drones: 2\nstart_hub: s 0 0\nhub: a x 1\nend_hub: e 2 0\n",
            "nb_drones: 2\nstart_hub: s 0 0\nhub: a 1 1 [zone=unknown]\n"
            "end_hub: e 2 0\n",
            "nb_drones: 2\nstart_hub: s 0 0\nhub: a 1 1 [max_drones=0]\n"
            "end_hub: e 2 0\n",
            "nb_drones: 2\nstart_hub: s 0 0\nhub: a 1 1 [foo=bar]\n"
            "end_hub: e 2 0\n",
            "nb_drones: 2\nstart_hub: s 0 0\nend_hub: e 1 0\n"
            "connection: s-e\nconnection: e-s\n",
            "nb_drones: 2\nstart_hub: s 0 0\nend_hub: e 1 0\n"
            "connection: s-missing\n",
            "nb_drones: 2\nstart_hub: s 0 0\nend_hub: e 1 0\n"
            "connection: s-s\n",
            "nb_drones: 2\nstart_hub: s 0 0\nend_hub: e 1 0\n"
            "connection: s-e [max_link_capacity=0]\n",
        ],
    )
    def test_invalid_maps_raise_parse_error(self, raw_map: str) -> None:
        """Invalid map syntax or schema must raise ParseError."""
        with pytest.raises(ParseError):
            MapParser().parse_lines(raw_map.splitlines())

    def test_start_and_end_ignore_max_drones(self) -> None:
        """max_drones on start_hub/end_hub must be ignored without error."""
        raw = """
        nb_drones: 4
        start_hub: s 0 0 [max_drones=1 color=green]
        end_hub: e 2 0 [max_drones=1 color=yellow]
        connection: s-e [max_link_capacity=4]
        """
        turns, _ = _solve_raw(raw)
        assert turns == 1

    def test_disconnected_map_raises_unsolvable(self) -> None:
        """Valid but disconnected maps must raise UnsolvableMapError."""
        raw = """
        nb_drones: 2
        start_hub: s 0 0
        end_hub: e 5 5
        hub: a 1 1
        connection: s-a
        """
        with pytest.raises(UnsolvableMapError):
            MapParser().parse_lines(raw.strip().splitlines())

    def test_blocked_bridge_raises_unsolvable(self) -> None:
        """Maps only connected through a blocked hub must be unsolvable."""
        raw = """
        nb_drones: 2
        start_hub: s 0 0
        hub: wall 1 0 [zone=blocked]
        end_hub: e 2 0
        connection: s-wall
        connection: wall-e
        """
        with pytest.raises(UnsolvableMapError):
            MapParser().parse_lines(raw.strip().splitlines())


class TestMechanicsAndRouting:
    """Verify movement rules, restricted transits, priorities, and limits."""

    def test_restricted_queuing_frees_link_on_arrival(self) -> None:
        """Second drone may enter restricted link on turn first arrives."""
        raw = """
        nb_drones: 2
        start_hub: s 0 0
        hub: r 1 0 [zone=restricted max_drones=1]
        end_hub: e 2 0
        connection: s-r [max_link_capacity=1]
        connection: r-e [max_link_capacity=1]
        """
        turns, lines = _solve_raw(raw)
        assert turns == 4
        assert lines == [
            "D1-s-r",
            "D1-r D2-s-r",
            "D1-e D2-r",
            "D2-e",
        ]

    def test_priority_zone_preferred_on_tie(self) -> None:
        """Priority route must be selected over equal-length normal route."""
        raw = """
        nb_drones: 1
        start_hub: s 0 0
        hub: norm 1 1 [zone=normal]
        hub: prio 1 -1 [zone=priority]
        end_hub: e 2 0
        connection: s-norm
        connection: norm-e
        connection: s-prio
        connection: prio-e
        """
        turns, lines = _solve_raw(raw)
        assert turns == 2
        assert lines == ["D1-prio", "D1-e"]

    def test_validator_rejects_waiting_on_restricted_link(self) -> None:
        """Validator must reject a drone that stalls mid-transit."""
        raw = """
        nb_drones: 1
        start_hub: s 0 0
        hub: r 1 0 [zone=restricted]
        end_hub: e 2 0
        connection: s-r
        connection: r-e
        """
        graph = MapParser().parse_lines(raw.strip().splitlines())
        bad_schedule = DroneSchedule(
            total_turns=4,
            moves_by_turn={
                1: [(1, "s-r")],
                2: [],
                3: [(1, "r")],
                4: [(1, "e")],
            },
        )
        with pytest.raises(SimulationError):
            SimulationValidator(graph).validate(bad_schedule)

    def test_validator_rejects_zone_capacity_overflow(self) -> None:
        """Validator must reject two drones occupying a cap-1 hub."""
        raw = """
        nb_drones: 2
        start_hub: s 0 0
        hub: h 1 0 [max_drones=1]
        end_hub: e 2 0
        connection: s-h [max_link_capacity=2]
        connection: h-e [max_link_capacity=2]
        """
        graph = MapParser().parse_lines(raw.strip().splitlines())
        bad_schedule = DroneSchedule(
            total_turns=2,
            moves_by_turn={
                1: [(1, "h"), (2, "h")],
                2: [(1, "e"), (2, "e")],
            },
        )
        with pytest.raises(SimulationError):
            SimulationValidator(graph).validate(bad_schedule)


class TestSubjectBenchmarks:
    """Verify exact optimal turn counts on all shipped subject maps."""

    @pytest.mark.parametrize("map_path,expected_turns", _EXPECTED_BENCHMARKS)
    def test_official_map_optimum(
        self, map_path: str, expected_turns: int
    ) -> None:
        """Each official map must validate and reach its exact optimum."""
        path = Path(map_path)
        if not path.exists():
            pytest.skip(f"Map file not found: {map_path}")
        graph = MapParser().parse_file(path)
        schedule = TimeExpandedSolver(graph).solve()
        result = Simulator(graph).run(schedule)
        assert result.total_turns == expected_turns
