"""Core data model classes for the drone simulation system.

Defines Drone, Cell, and Map classes representing the primary entities in the
simulation: individual drones, network zones, and the overall network topology.
"""


class Drone:
    """Represents a single drone entity in the simulation.

    Attributes:
        id: Unique identifier for the drone.
        x: Current x-coordinate position.
        y: Current y-coordinate position.
        step: Internal step counter (unused in current implementation).
        locked_move: Pending move for restricted zone traversal.
            Tuple of (src, dst) coordinates or None if not in transit.
        delivered: Boolean flag indicating if the drone has reached the goal.
    """

    def __init__(self, id: int = 0) -> None:
        """Initialize a new drone with given ID.

        Args:
            id: Unique identifier for the drone (default 0).
        """
        self.id = id
        self.x = 0
        self.y = 0
        self.step: int = 0
        self.locked_move: tuple[tuple[int, int], tuple[int, int]] | None = None
        self.delivered: bool = False


class Cell:
    """Represents a zone or hub in the network.

    Attributes:
        color: ANSI color code for terminal visualization.
        type: Zone type ("start", "end", "hub", or "normal").
        reset: ANSI reset code for terminal color.
        drones: List of drones currently occupying this cell.
        capacity: Maximum number of drones allowed in this cell.
        zone: Zone behavior type ("normal", "restricted", "priority",
            "blocked").
        reserved: Count of reserved capacity slots (unused in current
            implementation).
    """

    def __init__(self, color: str, type: str = "hub", capacity: int = 1,
                 zone: str = "normal") -> None:
        """Initialize a network cell with given properties.

        Args:
            color: ANSI color code string for visualization.
            type: Cell type identifier (default "hub").
            capacity: Maximum occupancy for drones (default 1).
            zone: Zone behavior type (default "normal").
        """
        self.color = color
        self.type = type
        self.reset = "\033[0m"
        self.drones: list[Drone] = []
        self.capacity = capacity
        self.zone = zone
        self.reserved = 0


class Map:
    """Represents the complete network topology for drone delivery.

    Manages the 2D grid of cells, node-to-cell mapping, capacity constraints,
    zone types, and edge/connection definitions. Provides the high-level graph
    abstraction for the planning and simulation algorithms.

    Attributes:
        cells: 2D list of Cell objects representing the network grid.
        width: Width of the grid (number of columns).
        height: Height of the grid (number of rows).
        nodes: List of all (x, y) node coordinates.
        capacity: Dict mapping node coordinates to max drone capacity.
        zone_by_node: Dict mapping node coordinates to zone type string.
        start: (x, y) coordinate of the start hub.
        goal: (x, y) coordinate of the end hub.
        restricted_nodes: Set of nodes with "restricted" zone type.
        blocked_nodes: Set of nodes with "blocked" zone type.
        priority_nodes: Set of nodes with "priority" zone type.
        link_capacity: Dict mapping (src, dst) tuples to max drones per link.
        edges: List of (src, dst) tuples representing network connections.
        num_drones: Total number of drones in the simulation.
    """

    def __init__(self, cells: list[list[Cell]],
                 connections: list[tuple[tuple[int, int], tuple[int, int]]],
                 num_drones: int,
                 link_capacity: dict[
                     tuple[tuple[int, int], tuple[int, int]], int
                 ] | None = None) -> None:
        """Initialize a network map from cells and connections.

        Args:
            cells: 2D grid of Cell objects.
            connections: List of (src, dst) network connections.
            num_drones: Total count of drones to simulate.
            link_capacity: Optional dict of per-link capacity limits.
        """
        self.cells = cells
        self.width = max(len(row) for row in cells)
        self.height = len(cells)
        self.nodes: list[tuple[int, int]] = []
        self.capacity: dict[tuple[int, int], int] = {}
        self.zone_by_node: dict[tuple[int, int], str] = {}
        self.start: tuple[int, int] = (0, 0)
        self.goal: tuple[int, int] = (0, 0)
        self.restricted_nodes: set[tuple[int, int]] = set()
        self.blocked_nodes: set[tuple[int, int]] = set()
        self.priority_nodes: set[tuple[int, int]] = set()
        self.link_capacity = link_capacity or {}
        self.extract_map_info()
        self.edges = connections
        self.num_drones = num_drones

    def extract_map_info(self) -> None:
        """Extract and catalog all nodes and special zones from the grid.

        Populates nodes list, capacity dict, zone_by_node mapping, and
        identifies start/end hubs and special zone categories (restricted,
        blocked, priority).
        """

        for y, row in enumerate(self.cells):
            for x, cell in enumerate(row):
                node = (x, y)
                self.nodes.append(node)
                self.capacity[node] = cell.capacity
                self.zone_by_node[node] = cell.zone

                if cell.type == "start":
                    self.start = node
                elif cell.type == "end":
                    self.goal = node

                if cell.zone == "restricted":
                    self.restricted_nodes.add(node)
                elif cell.zone == "blocked":
                    self.blocked_nodes.add(node)
                elif cell.zone == "priority":
                    self.priority_nodes.add(node)
