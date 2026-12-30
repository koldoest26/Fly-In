"""Interactive Tkinter graphical visualizer for Fly-in simulations."""

import tkinter as tk

from src.models import Graph, ZoneRole, ZoneType
from src.simulation import SimulationResult
from src.visualizer.colors import ColorPalette
from src.visualizer.replay import ReplayBuilder, TurnSnapshot

_CANVAS_W: int = 1080
_CANVAS_H: int = 660
_MARGIN: int = 75
_NODE_RADIUS: int = 24
_BG_COLOR: str = "#12161f"
_EDGE_COLOR: str = "#546e7a"
_TEXT_LIGHT: str = "#eceff1"


class GuiVisualizer:
    """Displays the drone network and animates turns using Tkinter."""

    def __init__(self, graph: Graph, result: SimulationResult) -> None:
        """Initialize the GUI visualizer with graph and simulation data."""
        self._graph: Graph = graph
        self._result: SimulationResult = result
        self._snapshots: list[TurnSnapshot] = ReplayBuilder(graph).build(
            result.total_turns, result.schedule.moves_by_turn
        )
        self._current_idx: int = 0
        self._playing: bool = False
        self._after_id: str | None = None
        self._delay_ms: int = 700
        self._coords: dict[str, tuple[float, float]] = self._compute_layout()

        self._root: tk.Tk = tk.Tk()
        self._root.title(
            f"Fly-in Visualizer - {graph.nb_drones} drones | "
            f"{result.total_turns} turns"
        )
        self._root.configure(bg=_BG_COLOR)

        self._status_var: tk.StringVar = tk.StringVar()
        self._moves_var: tk.StringVar = tk.StringVar()

        self._canvas: tk.Canvas = tk.Canvas(
            self._root,
            width=_CANVAS_W,
            height=_CANVAS_H,
            bg=_BG_COLOR,
            highlightthickness=0,
        )
        self._play_btn: tk.Button | None = None
        self._build_ui()

    def run(self) -> None:
        """Render the initial state and enter the Tkinter main loop."""
        self._draw_frame()
        self._root.mainloop()

    def _build_ui(self) -> None:
        """Create header labels, canvas, and playback controls."""
        top_bar = tk.Frame(self._root, bg="#1c2331", padx=12, pady=8)
        top_bar.pack(fill=tk.X)

        tk.Label(
            top_bar,
            textvariable=self._status_var,
            fg=_TEXT_LIGHT,
            bg="#1c2331",
            font=("Helvetica", 12, "bold"),
        ).pack(side=tk.LEFT)

        tk.Label(
            top_bar,
            text=(
                "Solid=Normal | Double=Restricted | "
                "Gold=Priority | X=Blocked"
            ),
            fg="#90a4ae",
            bg="#1c2331",
            font=("Helvetica", 10),
        ).pack(side=tk.RIGHT)

        self._canvas.pack(fill=tk.BOTH, expand=True)

        moves_bar = tk.Frame(self._root, bg="#1c2331", padx=12, pady=4)
        moves_bar.pack(fill=tk.X)
        tk.Label(
            moves_bar,
            textvariable=self._moves_var,
            fg="#80cbc4",
            bg="#1c2331",
            font=("Courier", 10),
            anchor=tk.W,
            justify=tk.LEFT,
        ).pack(fill=tk.X)

        ctrl = tk.Frame(self._root, bg="#12161f", pady=8)
        ctrl.pack(fill=tk.X)

        tk.Button(
            ctrl, text="|< Reset", command=self._reset, width=9
        ).pack(side=tk.LEFT, padx=6)
        tk.Button(
            ctrl, text="< Prev", command=self._prev_turn, width=9
        ).pack(side=tk.LEFT, padx=4)
        self._play_btn = tk.Button(
            ctrl, text="Play", command=self._toggle_play, width=10
        )
        self._play_btn.pack(side=tk.LEFT, padx=4)
        tk.Button(
            ctrl, text="Next >", command=self._next_turn, width=9
        ).pack(side=tk.LEFT, padx=4)

        tk.Label(
            ctrl, text="Speed (ms):", fg=_TEXT_LIGHT, bg="#12161f"
        ).pack(side=tk.LEFT, padx=(20, 4))
        speed_scale = tk.Scale(
            ctrl,
            from_=150,
            to=1500,
            orient=tk.HORIZONTAL,
            length=180,
            bg="#12161f",
            fg=_TEXT_LIGHT,
            highlightthickness=0,
            command=self._on_speed_change,
        )
        speed_scale.set(self._delay_ms)
        speed_scale.pack(side=tk.LEFT)

        self._root.bind("<Right>", lambda _ev: self._next_turn())
        self._root.bind("<Left>", lambda _ev: self._prev_turn())
        self._root.bind("<space>", lambda _ev: self._toggle_play())

    def _compute_layout(self) -> dict[str, tuple[float, float]]:
        """Map integer zone coordinates cleanly onto canvas pixels."""
        zones = list(self._graph.zones.values())
        xs = [z.x for z in zones]
        ys = [z.y for z in zones]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)

        span_x = max(max_x - min_x, 1)
        span_y = max(max_y - min_y, 1)
        usable_w = _CANVAS_W - 2 * _MARGIN
        usable_h = _CANVAS_H - 2 * _MARGIN

        coords: dict[str, tuple[float, float]] = {}
        for z in zones:
            px = (
                _CANVAS_W / 2.0
                if max_x == min_x
                else _MARGIN + ((z.x - min_x) / span_x) * usable_w
            )
            py = (
                _CANVAS_H / 2.0
                if max_y == min_y
                else _MARGIN + ((z.y - min_y) / span_y) * usable_h
            )
            coords[z.name] = (px, py)
        return coords

    def _draw_frame(self) -> None:
        """Redraw edges, zones, and drone markers for the active snapshot."""
        snap = self._snapshots[self._current_idx]
        self._canvas.delete("all")

        self._status_var.set(
            f"Turn {snap.turn} / {self._result.total_turns}   |   "
            f"Delivered: {snap.delivered_count} / {self._graph.nb_drones}"
        )
        if snap.moves:
            move_str = " ".join(
                f"D{d_id}-{tok}" for d_id, tok in snap.moves
            )
            self._moves_var.set(f"Moves: {move_str}")
        else:
            self._moves_var.set("Moves: (initial deployment at start_hub)")

        self._draw_connections()
        self._draw_zones(snap)
        self._draw_transit_drones(snap)

    def _draw_connections(self) -> None:
        """Draw all graph connections and capacity badges."""
        for conn in self._graph.connections:
            x1, y1 = self._coords[conn.zone_a]
            x2, y2 = self._coords[conn.zone_b]
            width = 2 + min(conn.max_link_capacity, 4)
            self._canvas.create_line(
                x1, y1, x2, y2, fill=_EDGE_COLOR, width=width
            )
            if conn.max_link_capacity > 1:
                mx, my = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                self._canvas.create_text(
                    mx,
                    my - 9,
                    text=f"cap:{conn.max_link_capacity}",
                    fill="#b0bec5",
                    font=("Helvetica", 8, "bold"),
                )

    def _draw_zones(self, snap: TurnSnapshot) -> None:
        """Draw zone circles, metadata labels, and resident drones."""
        for zone in self._graph.zones.values():
            cx, cy = self._coords[zone.name]
            fill = ColorPalette.hex_color(zone.color)
            outline = _TEXT_LIGHT
            width = 2
            dash: tuple[int, ...] = ()

            if zone.role == ZoneRole.START:
                outline = "#00e676"
                width = 4
            elif zone.role == ZoneRole.END:
                outline = "#ffd600"
                width = 4
            elif zone.zone_type == ZoneType.PRIORITY:
                outline = "#ffd54f"
                width = 3
            elif zone.zone_type == ZoneType.BLOCKED:
                outline = "#ef5350"
                dash = (4, 3)

            r = _NODE_RADIUS
            if dash:
                self._canvas.create_oval(
                    cx - r,
                    cy - r,
                    cx + r,
                    cy + r,
                    fill=fill,
                    outline=outline,
                    width=width,
                    dash=dash,
                )
            else:
                self._canvas.create_oval(
                    cx - r,
                    cy - r,
                    cx + r,
                    cy + r,
                    fill=fill,
                    outline=outline,
                    width=width,
                )

            if zone.zone_type == ZoneType.RESTRICTED:
                self._canvas.create_oval(
                    cx - r - 4,
                    cy - r - 4,
                    cx + r + 4,
                    cy + r + 4,
                    outline="#ff5252",
                    width=2,
                )
            elif zone.zone_type == ZoneType.BLOCKED:
                self._canvas.create_line(
                    cx - 10, cy - 10, cx + 10, cy + 10, fill="#ffffff", width=2
                )
                self._canvas.create_line(
                    cx - 10, cy + 10, cx + 10, cy - 10, fill="#ffffff", width=2
                )

            cap_str = "" if zone.is_unlimited else f" ({zone.max_drones})"
            self._canvas.create_text(
                cx,
                cy + r + 13,
                text=f"{zone.name}{cap_str}",
                fill=_TEXT_LIGHT,
                font=("Helvetica", 9, "bold"),
            )

            drones_here = snap.zone_drones.get(zone.name, [])
            if drones_here:
                label = (
                    f"D{drones_here[0]}"
                    if len(drones_here) == 1
                    else f"{len(drones_here)}D"
                )
                self._canvas.create_rectangle(
                    cx - 15,
                    cy - 10,
                    cx + 15,
                    cy + 10,
                    fill="#111111",
                    outline="#ffffff",
                    width=1,
                )
                self._canvas.create_text(
                    cx,
                    cy,
                    text=label,
                    fill="#ffffff",
                    font=("Helvetica", 9, "bold"),
                )

    def _draw_transit_drones(self, snap: TurnSnapshot) -> None:
        """Draw diamonds mid-edge for drones crossing restricted links."""
        grouped: dict[tuple[str, str], list[int]] = {}
        for tr in snap.in_transit:
            key = (tr.origin_zone, tr.destination_zone)
            grouped.setdefault(key, []).append(tr.drone_id)

        for (orig, dest), d_ids in grouped.items():
            x1, y1 = self._coords[orig]
            x2, y2 = self._coords[dest]
            mx, my = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            label = f"D{d_ids[0]}" if len(d_ids) == 1 else f"{len(d_ids)}D"
            self._canvas.create_polygon(
                mx, my - 13, mx + 17, my, mx, my + 13, mx - 17, my,
                fill="#ff7043",
                outline="#ffffff",
                width=2,
            )
            self._canvas.create_text(
                mx,
                my,
                text=label,
                fill="#ffffff",
                font=("Helvetica", 8, "bold"),
            )

    def _on_speed_change(self, val: str) -> None:
        """Update playback delay in milliseconds."""
        self._delay_ms = int(float(val))

    def _reset(self) -> None:
        """Stop playback and rewind to turn 0."""
        self._stop_play()
        self._current_idx = 0
        self._draw_frame()

    def _prev_turn(self) -> None:
        """Step backward by one turn."""
        self._stop_play()
        if self._current_idx > 0:
            self._current_idx -= 1
            self._draw_frame()

    def _next_turn(self) -> None:
        """Step forward by one turn."""
        if self._current_idx < len(self._snapshots) - 1:
            self._current_idx += 1
            self._draw_frame()
        else:
            self._stop_play()

    def _toggle_play(self) -> None:
        """Toggle automatic playback."""
        if self._playing:
            self._stop_play()
            return
        if self._current_idx >= len(self._snapshots) - 1:
            self._current_idx = 0
        self._playing = True
        if self._play_btn is not None:
            self._play_btn.config(text="Pause")
        self._schedule_next()

    def _stop_play(self) -> None:
        """Cancel any scheduled playback tick."""
        self._playing = False
        if self._play_btn is not None:
            self._play_btn.config(text="Play")
        if self._after_id is not None:
            self._root.after_cancel(self._after_id)
            self._after_id = None

    def _schedule_next(self) -> None:
        """Advance one turn and queue the following tick while playing."""
        if not self._playing:
            return
        self._draw_frame()
        if self._current_idx >= len(self._snapshots) - 1:
            self._stop_play()
            return
        self._current_idx += 1
        self._after_id = self._root.after(self._delay_ms, self._schedule_next)
