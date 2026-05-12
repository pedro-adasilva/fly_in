"""Maximum flow planning algorithms for optimal drone routing.

Implements the Dinic algorithm for computing maximum flow in
time-expanded networks. Uses flow decomposition to extract individual
drone paths that maximize throughput while respecting capacity
constraints.
"""

from objects import Map
from typing import Any, cast


def node_in(node: tuple[int, int],
            t: int) -> tuple[tuple[int, int], int, str]:
    """Create a time-expanded network "in" state node.

    Args:
        node: (x, y) coordinate tuple.
        t: Time step index.

    Returns:
        Tuple of (node, t, "in") representing entry state.
    """
    return (node, t, "in")


def node_out(node: tuple[int, int],
             t: int) -> tuple[tuple[int, int], int, str]:
    """Create a time-expanded network "out" state node.

    Args:
        node: (x, y) coordinate tuple.
        t: Time step index.

    Returns:
        Tuple of (node, t, "out") representing exit state.
    """
    return (node, t, "out")


class Edge:
    """Directed edge in the flow network with residual capacity tracking.

    Used by the Dinic algorithm to maintain both forward and backward edges
    for residual graph augmentation.

    Attributes:
        to: Target node object.
        cap: Current residual capacity.
        rev: Reverse edge reference for residual updates.
    """

    def __init__(self, to: object, cap: int) -> None:
        """Initialize a network edge.

        Args:
            to: Target node.
            cap: Initial capacity.
        """
        self.to: object = to
        self.cap: int = cap
        self.rev: Edge


class Dinic:
    """Dinic's maximum flow algorithm implementation.

    Solves the maximum flow problem efficiently using level graphs and blocking
    flows. Complexity O(V² * E) per iteration.

    Attributes:
        graph: Dict mapping nodes to list of outgoing Edge objects.
    """

    def __init__(self) -> None:
        """Initialize an empty flow network."""
        self.graph: dict[object, list[Edge]] = {}

    def add_edge(self, u: object,
                 v: object, cap: int) -> None:
        """Add a directed edge with given capacity and reverse edge.

        Args:
            u: Source node.
            v: Target node.
            cap: Edge capacity.
        """
        if u not in self.graph:
            self.graph[u] = []
        if v not in self.graph:
            self.graph[v] = []
        fwd: Edge = Edge(v, cap)
        bwd: Edge = Edge(u, 0)
        fwd.rev = bwd
        bwd.rev = fwd
        self.graph[u].append(fwd)
        self.graph[v].append(bwd)

    def bfs(self, s: object,
            t: object,
            level: dict[object, int]) -> bool:
        """Build level graph using BFS from source to sink.

        Args:
            s: Source node.
            t: Sink node.
            level: Dict to populate with distance levels from source.

        Returns:
            True if sink is reachable from source, False otherwise.
        """
        from collections import deque
        q = deque([s])
        level[s] = 0
        while q:
            u = q.popleft()
            for e in self.graph[u]:
                if e.cap > 0 and e.to not in level:
                    level[e.to] = level[u] + 1
                    q.append(e.to)
        return t in level

    def dfs(self, u: object,
            t: object, f: int,
            level: dict[object, int],
            it: dict[object, int]) -> int:
        """Find blocking flow from u to t using DFS (augmenting path search).

        Args:
            u: Current node.
            t: Sink node.
            f: Flow amount to push.
            level: Distance levels from source.
            it: Iterator indices for edge processing.

        Returns:
            Flow amount successfully pushed, or 0 if no path found.
        """
        if u == t:
            return f
        for i in range(it[u], len(self.graph[u])):
            it[u] = i
            e = self.graph[u][i]
            if e.cap > 0 and level[u] < level[e.to]:
                d = self.dfs(e.to, t, min(f, e.cap), level, it)
                if d:
                    e.cap -= d
                    e.rev.cap += d
                    return d
        return 0

    def max_flow(self, s: object,
                 t: object) -> int:
        """Compute maximum flow from source to sink.

        Args:
            s: Source node.
            t: Sink node.

        Returns:
            Maximum flow value (total units deliverable from s to t).
        """
        flow: int = 0
        INF: int = 10**9
        while True:
            level: dict[object, int] = {}
            if not self.bfs(s, t, level):
                break
            it: dict[object, int] = {u: 0 for u in self.graph}
            while True:
                f: int = self.dfs(s, t, INF, level, it)
                if not f:
                    break
                flow += f
        return flow


def is_restricted(node: tuple[int, int],
                  restricted_nodes: set[tuple[int, int]]) -> bool:
    """Check if a node is in the restricted zone set.

    Args:
        node: (x, y) coordinate to check.
        restricted_nodes: Set of restricted node coordinates.

    Returns:
        True if node is in restricted_nodes, False otherwise.
    """
    return node in restricted_nodes


def transit_node(u: tuple[int, int], v: tuple[int, int], t: int
                 ) -> tuple[str, tuple[int, int], tuple[int, int], int, int]:
    """Create a transit node representation for restricted zone entry.

    Args:
        u: Source node coordinate.
        v: Destination node coordinate.
        t: Time step.

    Returns:
        Tuple ("transit", u, v, t, 0) representing transit node state phase 0.
    """
    return ("transit", u, v, t, 0)


def transit_mid_node(u: tuple[int, int], v: tuple[int, int], t: int
                     ) -> tuple[
                         str, tuple[int, int], tuple[int, int], int, int]:
    """Create a transit node representation for restricted zone mid-transit.

    Args:
        u: Source node coordinate.
        v: Destination node coordinate.
        t: Time step.

    Returns:
        Tuple ("transit", u, v, t, 1) representing transit node state phase 1.
    """
    return ("transit", u, v, t, 1)


def build_time_graph(nodes: list[tuple[int, int]],
                     edges: list[tuple[tuple[int, int], tuple[int, int]]],
                     capacity: dict[tuple[int, int], int],
                     T: int, nb_drones: int,
                     zone_by_node: dict[tuple[int, int], str],
                     link_capacity: dict[
                         tuple[tuple[int, int], tuple[int, int]], int
                     ],
                     start: tuple[int, int],
                     goal: tuple[int, int]) -> Dinic:
    """Build time-expanded flow network for drone routing optimization.

    Expands the spatial network into T time layers, with per-node capacity
    constraints modeled via node splitting ("in"/"out" stages). Connectivity
    includes holding edges (remaining at a node) and movement edges (traversing
    connections). Restricted zones use the hold-at-source model.

    Args:
        nodes: List of (x, y) grid coordinates in the network.
        edges: List of (u, v) connection pairs between nodes.
        capacity: Dict mapping node to its throughput capacity.
        T: Time horizon (number of discrete time steps).
        nb_drones: Total drone count (for normalization).
        zone_by_node: Dict mapping node to zone type ("normal",
            "restricted", etc.).
        link_capacity: Dict mapping (u, v) connection to its capacity.
        start: Starting hub coordinate.
        goal: Goal zone coordinate.

    Returns:
        Dinic graph object with edges configured for time-expanded network.
    """
    dinic = Dinic()

    INF = nb_drones

    def zone_priority(z: str) -> int:
        # Prefer priority arcs when costs are tied.
        if z == "priority":
            return 0
        if z == "normal":
            return 1
        if z == "restricted":
            return 2
        return 3

    sorted_edges = sorted(edges, key=lambda e: zone_priority(
        zone_by_node.get(e[1], "normal")
    ))

    for t in range(T):

        for node in nodes:
            zone = zone_by_node.get(node, "normal")
            node_cap = capacity.get(node, INF)

            if zone == "blocked" and node not in (start, goal):
                node_cap = 0

            # 1. node capacity constraint
            dinic.add_edge(
                node_in(node, t),
                node_out(node, t),
                node_cap
            )

            # 2. hold
            if node_cap > 0:
                dinic.add_edge(
                    node_out(node, t),
                    node_in(node, t+1),
                    INF
                )

        # 3. movements
        for u, v in sorted_edges:
            zone_v = zone_by_node.get(v, "normal")

            if zone_v == "blocked":
                continue

            edge_cap = link_capacity.get((u, v), INF)
            if edge_cap <= 0:
                continue

            if zone_v == "restricted" and t + 1 <= T:
                # Hold-at-source model in simulator: the drone is held
                # at the source and jumps to the destination in the next
                # turn. To avoid overconserving the plan, the time horizon
                # is modeled as arrival at t+1.
                dinic.add_edge(
                    node_out(u, t),
                    node_in(v, t+1),
                    edge_cap
                )

            elif t + 1 <= T:
                dinic.add_edge(
                    node_out(u, t),
                    node_in(v, t+1),
                    edge_cap
                )

    return dinic


def find_min_T(nodes: list[tuple[int, int]],
               edges: list[tuple[tuple[int, int], tuple[int, int]]],
               capacity: dict[tuple[int, int], int],
               zone_by_node: dict[tuple[int, int], str],
               link_capacity: dict[
                   tuple[tuple[int, int], tuple[int, int]], int
               ],
               start: tuple[int, int],
               goal: tuple[int, int], nb_drones: int,
               max_T: int = 100,
               ) -> tuple[int | None, Dinic | None]:
    """Find minimum time horizon enabling all drones to reach goal.

    Performs linear search from T=1 to T=max_T, testing feasibility at each
    candidate via max flow computation. Returns as soon as a feasible T is
    found (guaranteeing minimality due to monotonicity: if T is feasible, all
    T' > T are also feasible).

    Args:
        nodes: Network node coordinates.
        edges: Network connectivity.
        capacity: Node capacity map.
        zone_by_node: Zone type assignment for each node.
        link_capacity: Edge capacity map.
        start: Source node coordinate.
        goal: Destination node coordinate.
        nb_drones: Number of drones to route.
        max_T: Upper limit on time horizon search (default 100).

    Returns:
        Tuple of (T, dinic) where T is minimum feasible time and dinic is the
        corresponding residual graph, or (None, None) if no feasible T exists
        within max_T.
    """
    for T in range(1, max_T+1):
        dinic = build_time_graph(
            nodes,
            edges,
            capacity,
            T,
            nb_drones,
            zone_by_node,
            link_capacity,
            start,
            goal,
        )

        s: tuple[tuple[int, int], int, str] = node_in(start, 0)
        t: tuple[tuple[int, int], int, str] = node_in(goal, T)

        flow: int = dinic.max_flow(s, t)

        if flow >= nb_drones:
            return T, dinic

    return None, None


def is_normal_node(n: object) -> bool:
    """Check if object is a 3-tuple representing a time-expanded network node.

    Args:
        n: Object to check (typically from graph keys).

    Returns:
        True if n is a tuple of exactly length 3, False otherwise.
    """
    if not isinstance(n, tuple):
        return False
    node_tuple: tuple[Any, ...] = n
    return len(node_tuple) == 3


def is_in_node(n: object) -> bool:
    """Check if node is a time-expanded "in" state node.

    Args:
        n: Object to check.

    Returns:
        True if n is a 3-tuple with third element == "in", False otherwise.
    """
    if not is_normal_node(n):
        return False
    return cast(tuple[object, object, object], n)[2] == "in"


def is_out_node(n: object) -> bool:
    """Check if node is a time-expanded "out" state node.

    Args:
        n: Object to check.

    Returns:
        True if n is a 3-tuple with third element == "out", False otherwise.
    """
    if not is_normal_node(n):
        return False
    return cast(tuple[object, object, object], n)[2] == "out"


def is_transit_node(n: object) -> bool:
    """Check if node is a transit state (for restricted zone traversal).

    Args:
        n: Object to check.

    Returns:
        True if n is a 5-tuple with first element == "transit", otherwise
        False.
    """
    if not isinstance(n, tuple):
        return False
    node_tuple: tuple[Any, ...] = n
    return len(node_tuple) == 5 and node_tuple[0] == "transit"


def extract_plan(dinic: Dinic | None, T: int
                 ) -> list[list[tuple[tuple[int, int], tuple[int, int]]]]:
    """Extract movement actions from residual graph after max flow.

    Reads the residual graph to decompose maximum flow into unit movements.
    For each time step, collects all (source, destination) movement edges with
    remaining reverse capacity, indicating flow paths used by drones.

    Args:
    Dinic instance with residual capacities after max_flow() computation,
        or None if planning failed.
        T: Time horizon for extracting movements.

    Returns:
        List of T movement sets, where each element is a list of (source,
        destination) tuples representing drone movements at that time step.
        Returns empty structure if dinic is None.
    """
    plan: list[list[tuple[tuple[int, int], tuple[int, int]]]] = [
        [] for _ in range(T)
    ]

    if dinic is None:
        return plan

    for u in dinic.graph:

        if not is_out_node(u):
            continue

        (node, t, _) = cast(tuple[tuple[int, int], int, str], u)

        for e in dinic.graph[u]:

            if e.rev.cap <= 0:
                continue

            v = e.to

            # 🔴 RESTRICTED CASE (enters transit)
            if is_transit_node(v):
                (_, src, dst, t0, phase) = cast(
                    tuple[str, tuple[int, int], tuple[int, int], int, int],
                    v,
                )

                if phase != 0:
                    continue

                if src == node and t0 == t:

                    for _ in range(e.rev.cap):
                        plan[t].append((src, dst))

                continue

            # 🟢 NORMAL CASE
            if is_in_node(v):
                (next_node, t2, _) = cast(
                    tuple[tuple[int, int], int, str],
                    v,
                )

                if t2 == t + 1 and node != next_node:
                    for _ in range(e.rev.cap):
                        plan[t].append((node, next_node))

    return plan


def compute_plan(map: Map
                 ) -> list[list[tuple[tuple[int, int], tuple[int, int]]]]:
    """Orchestrate entire drone routing planning process.

    Highest-level planning function that chains find_min_T → build_time_graph
    → max_flow → extract_plan. Determines if a feasible solution exists and
    returns the complete movement plan as a time-indexed sequence of actions.

    Args:
        map: Map object containing network topology, drone count, and zone
            info.

    Returns:
        List of movement sets indexed by time (one per time step), or empty
        list if no feasible plan exists for the map.
    """
    T, dinic = find_min_T(
        map.nodes,
        map.edges,
        map.capacity,
        map.zone_by_node,
        map.link_capacity,
        map.start,
        map.goal,
        map.num_drones,
    )

    if T is None:
        return []

    plan = extract_plan(dinic, T)
    return plan
