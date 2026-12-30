"""Entry point for the Fly-in drone routing simulation."""

import argparse
import math
import os
import sys

from src.exceptions import FlyInError
from src.models import Graph
from src.parser import MapParser
from src.simulation import SimulationResult, Simulator
from src.solver import TimeExpandedSolver
from src.visualizer import TerminalVisualizer


class FlyInApp:
    """Object-oriented CLI controller for the Fly-in application."""

    def __init__(self) -> None:
        """Initialize the CLI argument parser."""
        self._parser: argparse.ArgumentParser = self._build_arg_parser()

    def run(self, argv: list[str]) -> int:
        """Execute the Fly-in CLI pipeline with full error handling.

        Args:
            argv: Command-line arguments excluding the script name.

        Returns:
            Process exit code (0 on success, non-zero on failure).
        """
        args = self._parser.parse_args(argv)
        if not math.isfinite(args.delay) or args.delay < 0.0:
            print(
                "Error: --delay must be a finite non-negative number.",
                file=sys.stderr,
            )
            return 1

        try:
            graph = MapParser().parse_file(args.map_file)
            schedule = TimeExpandedSolver(graph).solve()
            result = Simulator(graph).run(schedule)
            return self._render_output(args, graph, result)
        except FlyInError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 1
        except BrokenPipeError:
            self._silence_stdout()
            return 0
        except KeyboardInterrupt:
            return 130

    def _render_output(
        self,
        args: argparse.Namespace,
        graph: Graph,
        result: SimulationResult,
    ) -> int:
        """Dispatch output to stats, terminal dashboard, stdout, or GUI."""
        if args.stats:
            print(
                f"{args.map_file}: OK | drones={graph.nb_drones} | "
                f"turns={result.total_turns}"
            )
            return 0

        term_vis = TerminalVisualizer(graph)
        if args.visual:
            term_vis.render_dashboard(result, delay=args.delay)
            return 0

        use_color = (not args.no_color) and sys.stdout.isatty()
        for line in term_vis.format_turn_lines(result, use_color=use_color):
            print(line)

        if args.gui:
            return self._run_gui(graph, result)
        return 0

    @staticmethod
    def _run_gui(graph: Graph, result: SimulationResult) -> int:
        """Launch the optional Tkinter graphical visualizer."""
        try:
            from src.visualizer.gui_visualizer import GuiVisualizer

            GuiVisualizer(graph, result).run()
        except Exception as exc:
            print(f"GUI unavailable ({exc}).", file=sys.stderr)
            return 1
        return 0

    @staticmethod
    def _silence_stdout() -> None:
        """Redirect stdout to os.devnull to avoid shutdown pipe errors."""
        try:
            devnull = os.open(os.devnull, os.O_WRONLY)
            os.dup2(devnull, sys.stdout.fileno())
            os.close(devnull)
        except OSError:
            pass

    @staticmethod
    def _build_arg_parser() -> argparse.ArgumentParser:
        """Create and configure the command-line argument parser."""
        arg_parser = argparse.ArgumentParser(
            description="Fly-in: optimal multi-drone routing simulation."
        )
        arg_parser.add_argument(
            "map_file", help="Path to the input map file."
        )
        arg_parser.add_argument(
            "--stats",
            action="store_true",
            help="Print compact benchmark summary instead of turn lines.",
        )
        arg_parser.add_argument(
            "--visual",
            action="store_true",
            help="Show colored turn-by-turn terminal dashboard.",
        )
        arg_parser.add_argument(
            "--gui",
            action="store_true",
            help="Launch the interactive Tkinter graphical visualizer.",
        )
        arg_parser.add_argument(
            "--delay",
            type=float,
            default=0.0,
            help="Delay in seconds between turns when using --visual.",
        )
        arg_parser.add_argument(
            "--no-color",
            action="store_true",
            help="Disable ANSI colors on standard output.",
        )
        return arg_parser


if __name__ == "__main__":
    sys.exit(FlyInApp().run(sys.argv[1:]))
