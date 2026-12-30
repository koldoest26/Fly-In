"""ANSI-colored terminal renderer for Fly-in simulations."""

import time

from src.models import Graph, ZoneType
from src.simulation import SimulationResult
from src.visualizer.colors import ColorPalette
from src.visualizer.replay import ReplayBuilder, TurnSnapshot


class TerminalVisualizer:
    """Renders colored move lines and turn-by-turn zone state summaries."""

    def __init__(self, graph: Graph) -> None:
        """Initialize the terminal visualizer for a given Graph."""
        self._graph: Graph = graph

    def format_turn_lines(
        self, result: SimulationResult, use_color: bool
    ) -> list[str]:
        """Format standard simulation lines with optional ANSI zone colors.

        Args:
            result: Validated SimulationResult.
            use_color: If True, apply ANSI colors to zone/connection tokens.

        Returns:
            List of formatted output lines (one per turn).
        """
        if not use_color:
            return list(result.turn_lines)

        lines: list[str] = []
        for turn in range(1, result.total_turns + 1):
            moves = result.schedule.moves_by_turn.get(turn, [])
            parts: list[str] = []
            for drone_id, token in moves:
                color = self._token_color(token)
                colored = ColorPalette.ansi_wrap(
                    f"D{drone_id}-{token}", color
                )
                parts.append(colored)
            lines.append(" ".join(parts))
        return lines

    def render_dashboard(
        self, result: SimulationResult, delay: float = 0.0
    ) -> None:
        """Print a turn-by-turn colored overview of movements and zone states.

        Args:
            result: Validated SimulationResult.
            delay: Optional pause in seconds between displayed turns.
        """
        snapshots = ReplayBuilder(self._graph).build(
            result.total_turns, result.schedule.moves_by_turn
        )
        total = self._graph.nb_drones
        header = (
            f"=== Fly-in Simulation | Drones: {total} | "
            f"Turns: {result.total_turns} ==="
        )
        print(ColorPalette.bold(header))
        self._print_legend()

        for snap in snapshots:
            self._print_snapshot(snap, result.total_turns)
            if delay > 0.0 and snap.turn < result.total_turns:
                time.sleep(delay)

    def _print_legend(self) -> None:
        """Print a compact legend of zone types."""
        print(
            ColorPalette.dim(
                "Zones: [N]=normal [P]=priority [R]=restricted(2t) "
                "[B]=blocked | Delivered count shown per turn"
            )
        )

    def _print_snapshot(self, snap: TurnSnapshot, total_turns: int) -> None:
        """Print a single turn's movements, zone occupancies, and transits."""
        total_drones = self._graph.nb_drones
        bar_width = 20
        filled = int((snap.delivered_count / total_drones) * bar_width)
        bar = "#" * filled + "-" * (bar_width - filled)
        title = (
            f"\nTurn {snap.turn}/{total_turns} "
            f"[{bar}] Delivered: {snap.delivered_count}/{total_drones}"
        )
        print(ColorPalette.bold(title))

        if snap.moves:
            move_tokens = [
                ColorPalette.ansi_wrap(
                    f"D{d_id}-{tok}", self._token_color(tok), bold=True
                )
                for d_id, tok in snap.moves
            ]
            print("  Moves:   " + " ".join(move_tokens))
        elif snap.turn == 0:
            print(ColorPalette.dim("  Moves:   (initial state)"))

        occupied_parts: list[str] = []
        for zone_name, drone_ids in snap.zone_drones.items():
            if not drone_ids:
                continue
            zone = self._graph.get_zone(zone_name)
            tag = self._type_tag(zone.zone_type)
            cap = "inf" if zone.is_unlimited else str(zone.max_drones)
            d_str = ",".join(f"D{d_id}" for d_id in drone_ids)
            label = f"{zone_name}{tag}({len(drone_ids)}/{cap}):[{d_str}]"
            occupied_parts.append(ColorPalette.ansi_wrap(label, zone.color))

        print("  Zones:   " + " | ".join(occupied_parts))

        if snap.in_transit:
            transit_parts = [
                ColorPalette.ansi_wrap(
                    (
                        f"D{tr.drone_id}@{tr.connection_name}"
                        f"->{tr.destination_zone}"
                    ),
                    self._graph.get_zone(tr.destination_zone).color,
                )
                for tr in snap.in_transit
            ]

            print("  Transit: " + " | ".join(transit_parts))

    def _token_color(self, token: str) -> str | None:
        """Determine the color label associated with a move target token."""
        if self._graph.has_zone(token):
            return self._graph.get_zone(token).color
        for conn in self._graph.connections:
            if conn.name == token:
                zone_b = self._graph.get_zone(conn.zone_b)
                if zone_b.zone_type == ZoneType.RESTRICTED:
                    return zone_b.color
                return self._graph.get_zone(conn.zone_a).color
        return None

    @staticmethod
    def _type_tag(zone_type: ZoneType) -> str:
        """Return a short bracketed tag for a ZoneType."""
        tags = {
            ZoneType.NORMAL: "[N]",
            ZoneType.PRIORITY: "[P]",
            ZoneType.RESTRICTED: "[R]",
            ZoneType.BLOCKED: "[B]",
        }
        return tags[zone_type]
