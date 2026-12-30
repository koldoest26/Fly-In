*This project has been created as part of the 42 curriculum by luisesti.*

# Fly-in

## Description

**Fly-in** is a multi-drone routing and scheduling system written in Python 3.10+. Given a network of connected zones with distinct movement costs (`normal`, `priority`, `restricted`, `blocked`), zone occupancy capacities (`max_drones`), and bidirectional link capacities (`max_link_capacity`), the program computes a conflict-free, turn-by-turn schedule that delivers all drones from `start_hub` to `end_hub` in the **minimum possible number of simulation turns**.

All graph structures and flow algorithms are implemented from scratch without external graph libraries, following a modular object-oriented architecture, strict static type checking (`mypy --strict`), `flake8` compliance, and independent turn-by-turn rule validation.

---

## Instructions

### Requirements

- Python 3.10 or later
- `tkinter` (optional, only required for the `--gui` graphical visualizer)

### 1. Environment Setup & Installation

Create and activate a virtual environment, then install development dependencies:

```bash
python3 -m venv venv
source venv/bin/activate
make install
```

To deactivate the virtual environment when finished:

```bash
deactivate
```

### 2. Makefile Commands

| Command | Description |
| :--- | :--- |
| `make install` | Installs project dependencies from `requirements.txt`. |
| `make run` | Runs `main.py` using the default `example_map.txt`. |
| `make run MAP=<path>` | Runs `main.py` on a specific map file. |
| `make debug` | Launches `main.py` inside Python's `pdb` debugger (`example_map.txt`). |
| `make debug MAP=<path>` | Launches `main.py` inside `pdb` on a specific map file. |
| `make lint` | Runs `flake8 .` and `mypy` with the mandatory subject flags. |
| `make lint-strict` | Runs `flake8 .` and `mypy --strict .`. |
| `make clean` | Removes `__pycache__`, `.mypy_cache`, and `.pytest_cache`. |

### 3. CLI Execution & Visualization Modes

View all available options:

```bash
python3 main.py --help
```

Run standard simulation output (ANSI colored in an interactive terminal, plain text when piped):

```bash
python3 main.py example_map.txt
python3 main.py maps/hard/02_capacity_hell.txt
```

Disable ANSI colors explicitly (pure plain-text output):

```bash
python3 main.py --no-color maps/hard/02_capacity_hell.txt
```

Show compact benchmark statistics (drone count and total turns):

```bash
python3 main.py --stats maps/challenger/01_the_impossible_dream.txt
```

Display the colored turn-by-turn terminal dashboard with zone occupancies and progress bar:

```bash
python3 main.py --visual maps/hard/02_capacity_hell.txt
python3 main.py --visual --delay 0.3 maps/hard/02_capacity_hell.txt
```

Launch the interactive Tkinter graphical visualizer (`Space` to Play/Pause, `Left`/`Right` arrows to step turns):

```bash
python3 main.py --gui maps/hard/02_capacity_hell.txt
```

### 4. Running All Official Benchmarks

Evaluate all maps in `maps/` and print their optimal turn counts:

```bash
for f in maps/*/*.txt; do python3 main.py --stats "$f"; done
```

### 5. Unit & Integration Tests (`pytest`)

Run the full test suite (parser errors, movement/transit mechanics, validator checks, and official map benchmarks):

```bash
python3 -m pytest -v
```

Run a specific test class or test by keyword:

```bash
python3 -m pytest -v -k "TestMapParserErrors"
python3 -m pytest -v -k "TestMechanicsAndRouting"
python3 -m pytest -v -k "TestSubjectBenchmarks"
```

### 6. Linting & Static Type Checking (Direct Commands)

Run `flake8` and `mypy` directly without `make`:

```bash
flake8 .
mypy --warn-return-any --warn-unused-ignores --ignore-missing-imports --disallow-untyped-defs --check-untyped-defs .
mypy --strict .
```

### 7. Robustness, Edge-Case & Stress Checks

Verify graceful error handling (no unhandled tracebacks) and large-fleet scalability:

```bash
# Missing file
python3 main.py nonexistent_map.txt

# Binary / non-UTF-8 file
python3 main.py /bin/ls

# Invalid non-finite delay
python3 main.py --visual --delay inf example_map.txt

# Piping output (clean BrokenPipeError handling)
python3 main.py maps/challenger/01_the_impossible_dream.txt | head -n 1

# Stress test with 500 drones on Ultimate Challenge
sed 's/^nb_drones:.*/nb_drones: 500/' maps/hard/03_ultimate_challenge.txt > /tmp/test_500.txt
time python3 main.py --stats /tmp/test_500.txt
rm /tmp/test_500.txt
```

---

## Algorithm and Implementation Strategy

### Architecture

The project is organized into five object-oriented packages under `src/` plus an OOP CLI controller (`FlyInApp`) in `main.py`:

- `src/models/`: Immutable domain entities (`Zone`, `Connection`), mutable `Drone` state, and a custom adjacency-list `Graph` with BFS reachability verification.
- `src/parser/`: Strict `MapParser` enforcing syntax, schema, and duplicate-link constraints with line-numbered `ParseError` messages and `UnsolvableMapError` detection.
- `src/solver/`: Custom iterative `DinicNetwork` (`flow_network.py`) and `TimeExpandedSolver` (`path_solver.py`).
- `src/simulation/`: `Simulator` and an independent `SimulationValidator` that replays every turn to assert zero capacity violations, zero collisions, and exact compliance with restricted transit rules.
- `src/visualizer/`: `ColorPalette`, `ReplayBuilder`, `TerminalVisualizer`, and `GuiVisualizer`.

### Time-Expanded Incremental Dinic Max-Flow

Greedy pathfinding heuristics fail on complex bottleneck maps and overlapping routes. To guarantee the mathematical optimum while scaling smoothly to hundreds of drones, `TimeExpandedSolver` builds an incremental **Time-Expanded Network** solved with **Dinic's algorithm** (iterative DFS to avoid Python recursion limits):

1. **Exact lower bound:** Forward Dijkstra computes the minimum single-drone latency $t_{\min}$ and prunes unreachable `(zone, turn)` pairs. A static maximum-flow pass computes the network's maximum per-turn throughput $F$, giving the tight lower bound $T_{\text{low}} = t_{\min} + \lceil N / F \rceil - 1$ before running flow augmentation.
2. **Vertex splitting & star source:** Every accessible zone $u$ at turn $t$ is split into $(u_{\text{in}}, t) \to (u_{\text{out}}, t)$ with capacity `max_drones` (unlimited at `start_hub` and `end_hub`). A super-source connects directly to `(start_hub, t)` at every turn so waiting at `start_hub` incurs zero graph-depth overhead.
3. **Restricted 2-turn transits:** Entering a `restricted` zone inserts a dedicated 2-turn transit chain $(u_{\text{out}}, t-2) \to \text{tr}_{\text{in}} \to \text{tr}_{\text{out}} \to (v_{\text{in}}, t)$ with capacity `max_link_capacity`. Drones occupy the link at $t-1$, cannot stall in transit, and free the link upon arrival at $t$. Because both 2-turn normal paths and 2-turn restricted transits span identical edge lengths, BFS levels stay strictly aligned with turn duration.
4. **Priority preference:** Backward weighted Dijkstra from `end_hub` scores all directed arcs so `priority` routes are inserted ahead of `normal` and `restricted` alternatives in adjacency lists, breaking equal-turn ties in favor of priority zones without sacrificing optimality.
5. **Bidirectional conflict safeguard & decomposition:** Layers expand incrementally until total flow reaches `nb_drones`. Any opposite-direction link capacity overflow on the same turn is detected and resolved iteratively; integer flow is then decomposed into individual drone paths and independently verified by `SimulationValidator`.

### Performance Benchmarks

| Difficulty | Map | Drones | Optimum | Achieved |
| :--- | :--- | :---: | :---: | :---: |
| Easy | `01_linear_path.txt` | 2 | 4 | 4 |
| Easy | `02_simple_fork.txt` | 4 | 4 | 4 |
| Easy | `03_basic_capacity.txt` | 4 | 4 | 4 |
| Medium | `01_dead_end_trap.txt` | 5 | 8 | 8 |
| Medium | `02_circular_loop.txt` | 6 | 10 | 10 |
| Medium | `03_priority_puzzle.txt` | 5 | 6 | 6 |
| Hard | `01_maze_nightmare.txt` | 8 | 13 | 13 |
| Hard | `02_capacity_hell.txt` | 12 | 16 | 16 |
| Hard | `03_ultimate_challenge.txt` | 15 | 26 | 26 |
| Challenger | `01_the_impossible_dream.txt` | 25 | 43 | 43 |

---

## Visual Representation

Both visualizers use optional zone `color` metadata (supporting standard names plus deterministic ANSI/hex fallbacks for arbitrary color labels):

- **Colored Standard Output (default in TTY):** Colorizes each `D<ID>-<zone>` or `D<ID>-<connection>` token by target zone color and automatically switches to clean plain text when piped or when `--no-color` is passed.
- **Terminal Dashboard (`--visual`):** Displays a turn-by-turn breakdown with a delivery progress bar, colored move tokens, active zone occupancies (`current/max`), zone type badges (`[N]`, `[P]`, `[R]`, `[B]`), and drones in transit on restricted links.
- **Interactive Tkinter GUI (`--gui`):** Renders the graph from integer `(x, y)` coordinates with visual markers for start/end hubs, priority borders, double-ring restricted zones, crossed blocked zones, and link capacities. Drones are shown on hubs and mid-edge as diamonds during restricted transits, with `Play/Pause`, `Prev/Next`, `Reset`, keyboard shortcuts (`Space`, `Left`, `Right`), and a speed slider.

**How this enhances the user experience:** Raw turn logs (`D<ID>-<zone>`) become hard to follow on dense maps with 10+ drones. Mapping zone colors, capacity counters, and mid-link transit diamonds directly onto the terminal dashboard and spatial GUI lets users immediately spot bottlenecks, verify that restricted 2-turn transits and capacity limits are respected, and step backward or forward through complex schedules without manually tracing text output.


---

## Example Input and Expected Output

### Example Input (`example_map.txt`)

```text
nb_drones: 3
start_hub: start 0 0 [color=green]
end_hub: goal 10 0 [color=yellow]
hub: fast 5 2 [zone=priority color=cyan]
hub: slow 5 -2 [zone=restricted color=red]
hub: wall 5 0 [zone=blocked color=gray]
connection: start-fast
connection: fast-goal
connection: start-slow
connection: slow-goal
connection: start-wall
connection: wall-goal
```

### Expected Output (`python3 main.py --no-color example_map.txt`)

```text
D1-fast D2-start-slow
D1-goal D2-slow D3-fast
D2-goal D3-goal
```

- Turn 1: `D1` enters the `priority` zone `fast`, while `D2` enters the 2-turn `restricted` link `start-slow` (`wall` is skipped because it is `blocked`).
- Turn 2: `D1` reaches `goal`, freeing `fast` on the same turn so `D3` enters `fast`, while `D2` completes its mandatory arrival at `slow`.
- Turn 3: `D2` and `D3` reach `goal`, finishing in 3 turns.

---

## Resources

### Technical References

- Ahuja, R. K., Magnanti, T. L., & Orlin, J. B. — *Network Flows: Theory, Algorithms, and Applications* (Time-Expanded Networks & Maximum Flows).
- Dinic, E. A. (1970) — *Algorithm for solution of a problem of maximum flow in a network with power estimation*.
- Ford, L. R., & Fulkerson, D. R. (1958) — *Constructing Maximal Dynamic Flows from Static Flows*.
- Python 3 Official Documentation (`typing`, `dataclasses`, `heapq`, `tkinter`) — https://docs.python.org/3/
- PEP 8, PEP 257, `flake8`, and `mypy` documentation.

### Use of AI

An AI coding assistant was used as a collaborative tool during development for:
- Structuring the modular OOP architecture, strict type annotations, and PEP 257 docstrings.
- Designing and optimizing the time-expanded Dinic flow solver, strict parser edge cases, and independent simulation validator.
- Writing the `pytest` test suite, visualizers, and documentation.

All algorithms, flow mechanics, error handling paths, and performance benchmarks were reviewed, stress-tested, and verified locally.
