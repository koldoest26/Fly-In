"""Custom Dinic maximum-flow engine for time-expanded drone routing."""

from collections import deque


class FlowEdge:
    """Directed edge in a residual flow network.

    Attributes:
        to: Destination node index.
        rev: Index of the reverse edge in the adjacency list of ``to``.
        cap: Remaining residual capacity.
        flow: Current flow pushed through this edge.
        is_forward: True for original edges, False for residual back-edges.
    """

    __slots__ = ("to", "rev", "cap", "flow", "is_forward")

    def __init__(
        self,
        to: int,
        rev: int,
        cap: int,
        is_forward: bool = True,
    ) -> None:
        """Initialize a residual flow edge.

        Args:
            to: Destination node index.
            rev: Index of the reverse edge in ``to``'s adjacency list.
            cap: Initial residual capacity.
            is_forward: Whether this is a forward edge.
        """
        self.to: int = to
        self.rev: int = rev
        self.cap: int = cap
        self.flow: int = 0
        self.is_forward: bool = is_forward


class DinicNetwork:
    """Incremental maximum-flow solver using Dinic's algorithm."""

    def __init__(self) -> None:
        """Initialize an empty residual flow network."""
        self._adj: list[list[FlowEdge]] = []

    @property
    def node_count(self) -> int:
        """Return the total number of nodes in the network."""
        return len(self._adj)

    def add_node(self) -> int:
        """Append a new node to the network and return its index."""
        node_id = len(self._adj)
        self._adj.append([])
        return node_id

    def add_edge(self, u: int, v: int, cap: int) -> FlowEdge:
        """Add a directed edge ``(u -> v)`` and its residual back-edge.

        Args:
            u: Origin node index.
            v: Destination node index.
            cap: Maximum flow capacity (non-negative).

        Returns:
            The forward FlowEdge instance for later flow inspection.
        """
        fwd = FlowEdge(to=v, rev=len(self._adj[v]), cap=cap, is_forward=True)
        rev = FlowEdge(to=u, rev=len(self._adj[u]), cap=0, is_forward=False)
        self._adj[u].append(fwd)
        self._adj[v].append(rev)
        return fwd

    def get_edges(self, u: int) -> list[FlowEdge]:
        """Return all outgoing residual edges from node ``u``."""
        return self._adj[u]

    def push_flow(self, source: int, sink: int, needed_flow: int) -> int:
        """Augment flow from ``source`` to ``sink`` up to ``needed_flow``.

        Args:
            source: Source node index.
            sink: Sink node index.
            needed_flow: Maximum additional flow units to push.

        Returns:
            Total additional flow units pushed during this call.
        """
        total_pushed = 0
        adj = self._adj

        while total_pushed < needed_flow:
            node_count = len(adj)
            level = [-1] * node_count
            level[source] = 0
            queue: deque[int] = deque([source])

            while queue:
                u = queue.popleft()
                if u == sink:
                    break
                next_level = level[u] + 1
                for edge in adj[u]:
                    if edge.cap > 0 and level[edge.to] < 0:
                        level[edge.to] = next_level
                        queue.append(edge.to)

            if level[sink] < 0:
                break

            iter_idx = [0] * node_count
            while total_pushed < needed_flow:
                pushed = self._dfs_iterative(
                    source, sink, needed_flow - total_pushed, level, iter_idx
                )
                if pushed == 0:
                    break
                total_pushed += pushed

        return total_pushed

    def _dfs_iterative(
        self,
        source: int,
        sink: int,
        limit: int,
        level: list[int],
        iter_idx: list[int],
    ) -> int:
        """Find a single blocking augmenting path without recursion limits."""
        adj = self._adj
        stack_node: list[int] = [source]
        stack_edge: list[FlowEdge] = []

        while stack_node:
            u = stack_node[-1]
            if u == sink:
                bottleneck = limit
                for edge in stack_edge:
                    if edge.cap < bottleneck:
                        bottleneck = edge.cap
                for edge in stack_edge:
                    edge.cap -= bottleneck
                    edge.flow += bottleneck
                    rev_edge = adj[edge.to][edge.rev]
                    rev_edge.cap += bottleneck
                    rev_edge.flow -= bottleneck
                return bottleneck

            adj_u = adj[u]
            idx = iter_idx[u]
            next_level = level[u] + 1
            advanced = False

            while idx < len(adj_u):
                edge = adj_u[idx]
                if edge.cap > 0 and level[edge.to] == next_level:
                    iter_idx[u] = idx
                    stack_edge.append(edge)
                    stack_node.append(edge.to)
                    advanced = True
                    break
                idx += 1

            if not advanced:
                iter_idx[u] = len(adj_u)
                level[u] = -1
                stack_node.pop()
                if stack_edge:
                    stack_edge.pop()

        return 0
