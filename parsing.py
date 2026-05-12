"""Map file parsing and validation module.

Handles reading, validating, and converting map files into network graph
objects. Provides strict validation of map syntax to catch user errors
early.
"""

from objects import Cell
import re


MAX_DRONES = 99
MAX_ZONES = 500
MAX_CONNECTIONS = 2000
MAX_GRID_SPAN_X = 300
MAX_GRID_SPAN_Y = 300


class Clr:
    """ANSI color code constants for terminal visualization.

    Maps color names to their corresponding ANSI escape sequences for
    cell rendering in the map display.

    Attributes:
        clrs: Dict mapping color names to ANSI escape code strings.
    """

    clrs = {
            "red": "\033[41m",
            "green": "\033[42m",
            "blue": "\033[44m",
            "reset": "\033[0m",
            "yellow": "\033[43m",
            "cyan": "\033[46m",
            "orange": "\033[48;5;208m",
            "magenta": "\033[45m",
            "white": "\033[47m",
            "gold": "\033[48;5;220m",
            "silver": "\033[48;5;250m",
            "brown": "\033[48;5;94m",
            "purple": "\033[48;5;93m",
            "pink": "\033[48;5;218m",
            "lime": "\033[48;5;154m",
            "maroon": "\033[48;5;161m",
            "black": "\033[48;5;238m",
            "darkred": "\033[48;5;160m",
            "rainbow": "\033[48;5;218m",
            "violet": "\033[48;5;93m",
            "crimson": "\033[48;5;162m",
        }


def validate_map_input(text: str) -> None:
    """Validate map file structure and syntax before full parsing.

    Performs comprehensive syntax and semantic validation of map format:
    - Checks nb_drones line presence and format
    - Validates all zone definitions (start_hub, end_hub, hub)
    - Validates all connections
    - Enforces capacity and size limits
    - Detects duplicate definitions and invalid zone types

    Args:
        text: Path to the map file to validate.

    Raises:
        FileNotFoundError: If the map file does not exist.
        ValueError: If the map format is invalid, with line number and
            cause.
    """

    valid_zone_types = {"normal", "blocked", "restricted", "priority"}

    def fail(line_no: int, cause: str) -> None:
        raise ValueError(f"Line {line_no}: {cause}")

    def parse_metadata(meta_text: str, line_no: int) -> dict[str, str]:
        if not meta_text:
            return {}

        if not (
            meta_text.startswith("[")
            and meta_text.endswith("]")
            and meta_text.count("[") == 1
            and meta_text.count("]") == 1
        ):
            fail(line_no, "invalid metadata block syntax")

        inner = meta_text[1:-1].strip()
        if not inner:
            fail(line_no, "empty metadata block")

        attrs: dict[str, str] = {}
        for token in inner.split():
            if token.count("=") != 1:
                fail(line_no, f"invalid metadata token '{token}'")
            key, value = token.split("=", 1)
            if not key or not value:
                fail(line_no, f"invalid metadata token '{token}'")
            attrs[key] = value
        return attrs

    zone_re = re.compile(
        r"^(start_hub|end_hub|hub):\s+([^\s-]+)\s+(-?\d+)\s+(-?\d+)"
        r"(?:\s+(\[[^\]]+\]))?\s*$"
    )
    connection_re = re.compile(
        r"^connection:\s+([^\s-]+)-([^\s-]+)"
        r"(?:\s+(\[[^\]]+\]))?\s*$"
    )

    try:
        with open(text, "r", encoding="utf-8") as file:
            raw_lines = file.readlines()
    except FileNotFoundError:
        raise FileNotFoundError(f"File not found: {text}")

    first_data_line_no: int | None = None
    first_data_line: str | None = None
    for idx, raw in enumerate(raw_lines, start=1):
        stripped = raw.strip()
        if not stripped or stripped.startswith("#"):
            continue
        first_data_line_no = idx
        first_data_line = stripped
        break

    if first_data_line_no is None or first_data_line is None:
        raise ValueError("Line 1: empty map file")

    nb_re = re.compile(r"^nb_drones:\s*([1-9]\d*)\s*$")
    nb_match = nb_re.match(first_data_line)
    if nb_match is None:
        fail(
            first_data_line_no,
            "first non-comment line must be 'nb_drones: <positive_integer>'",
        )
    assert nb_match is not None

    nb_drones = int(nb_match.group(1))
    if nb_drones > MAX_DRONES:
        fail(
            first_data_line_no,
            f"nb_drones exceeds limit ({MAX_DRONES})",
        )

    seen_nb_line = first_data_line_no
    defined_zones: set[str] = set()
    seen_connections: set[tuple[str, str]] = set()
    start_count = 0
    end_count = 0
    min_x: int | None = None
    max_x: int | None = None
    min_y: int | None = None
    max_y: int | None = None

    for idx, raw in enumerate(raw_lines, start=1):
        stripped = raw.strip()
        if not stripped or stripped.startswith("#"):
            continue

        if stripped.startswith("nb_drones:"):
            if idx != seen_nb_line:
                fail(idx, "nb_drones must be defined only once")
            continue

        zone_match = zone_re.match(stripped)
        if zone_match is not None:
            kind, name, raw_x, raw_y, meta = zone_match.groups()
            x = int(raw_x)
            y = int(raw_y)

            if "-" in name or " " in name:
                fail(idx, f"invalid zone name '{name}'")

            if name in defined_zones:
                fail(idx, f"duplicate zone name '{name}'")
            defined_zones.add(name)

            if len(defined_zones) > MAX_ZONES:
                fail(idx, f"too many zones (limit {MAX_ZONES})")

            min_x = x if min_x is None else min(min_x, x)
            max_x = x if max_x is None else max(max_x, x)
            min_y = y if min_y is None else min(min_y, y)
            max_y = y if max_y is None else max(max_y, y)

            if (max_x - min_x + 1) > MAX_GRID_SPAN_X:
                fail(idx, f"map width exceeds limit ({MAX_GRID_SPAN_X})")
            if (max_y - min_y + 1) > MAX_GRID_SPAN_Y:
                fail(idx, f"map height exceeds limit ({MAX_GRID_SPAN_Y})")

            attrs = parse_metadata(meta or "", idx)

            zone_type = attrs.get("zone", "normal")
            if zone_type not in valid_zone_types:
                fail(idx, f"invalid zone type '{zone_type}'")

            if "max_drones" in attrs:
                raw_max = attrs["max_drones"]
                if not raw_max.isdigit() or int(raw_max) <= 0:
                    fail(idx, "max_drones must be a positive integer")

            if kind == "start_hub":
                start_count += 1
            elif kind == "end_hub":
                end_count += 1
            continue

        connection_match = connection_re.match(stripped)
        if connection_match is not None:
            a, b, meta = connection_match.groups()

            if a not in defined_zones or b not in defined_zones:
                unknown = a if a not in defined_zones else b
                fail(
                    idx,
                    f"connection uses undefined zone '{unknown}'",
                )

            canonical: tuple[str, str]
            if a <= b:
                canonical = (a, b)
            else:
                canonical = (b, a)
            if canonical in seen_connections:
                fail(idx, f"duplicate connection '{a}-{b}'")
            seen_connections.add(canonical)

            if len(seen_connections) > MAX_CONNECTIONS:
                fail(idx, f"too many connections (limit {MAX_CONNECTIONS})")

            attrs = parse_metadata(meta or "", idx)
            if "max_link_capacity" in attrs:
                raw_cap = attrs["max_link_capacity"]
                if not raw_cap.isdigit() or int(raw_cap) <= 0:
                    fail(idx, "max_link_capacity must be a positive integer")
            continue

        fail(idx, "invalid line format")

    if start_count != 1:
        raise ValueError(
            "Line 1: map must define exactly one start_hub"
        )
    if end_count != 1:
        raise ValueError(
            "Line 1: map must define exactly one end_hub"
        )


def read_map(text: str) -> tuple[
    int,
    dict[str, tuple[int, int]],
    dict[str, Cell],
    list[tuple[str, str, int]],
]:
    """Parse map file and extract zones, positions, and connections.

    Reads zone definitions (hubs with metadata) and connection edges from
    the map file, converting them into structured data for network building.

    Args:
        text: Path to the map file to read.

    Returns:
        Tuple of:
        - nb_drones: Number of drones (int).
        - name_to_pos: Dict mapping zone name to (x, y) coordinates.
        - name_to_cell: Dict mapping zone name to Cell objects.
        - edges: List of (name_a, name_b, capacity) tuples.

    Raises:
        FileNotFoundError: If the map file does not exist.
    """

    nb_drones: int = 0
    name_to_pos: dict[str, tuple[int, int]] = {}
    name_to_cell: dict[str, Cell] = {}
    edges: list[tuple[str, str, int]] = []

    def parse_attrs(attrs_text: str) -> dict[str, str]:
        attrs: dict[str, str] = {}
        for token in attrs_text.split():
            if "=" not in token:
                continue
            key, value = token.split("=", 1)
            attrs[key.strip()] = value.strip()
        return attrs

    try:
        with open(text, "r") as f:
            lines = [line.strip() for line in f
                     if line.strip() and not line.startswith("#")]
    except FileNotFoundError:
        raise FileNotFoundError(f"File not found: {text}")

    for line in lines:

        # 🔹 nb_drones
        if line.startswith("nb_drones"):
            nb_drones = int(line.split(":")[1].strip())

        # 🔹 hubs (start, hub, end)
        elif "hub:" in line:
            # ejemplo:
            # start_hub: start 0 0 [color=green max_drones=4]

            _, right = line.split(":", 1)
            parts = right.strip().split()

            name = parts[0]
            x = int(parts[1])
            y = int(parts[2])

            attrs = ""
            if "[" in right and "]" in right:
                attrs = right.split("[", 1)[1].split("]", 1)[0]
            attrs_dict = parse_attrs(attrs)

            color = "reset"
            capacity = 1
            cell_type = "normal"

            if "color" in attrs_dict:
                color = Clr.clrs.get(attrs_dict["color"], Clr.clrs["silver"])

            if "max_drones" in attrs_dict:
                capacity = int(attrs_dict["max_drones"])

            zone = attrs_dict.get("zone", "normal")

            if "start_hub" in line:
                cell_type = "start"
                if "max_drones" not in attrs_dict:
                    capacity = 999999
            elif "end_hub" in line:
                cell_type = "end"
                if "max_drones" not in attrs_dict:
                    capacity = 999999

            pos = (x, y)

            name_to_pos[name] = pos
            name_to_cell[name] = Cell(color, type=cell_type,
                                      capacity=capacity, zone=zone)

        # 🔹 conexiones
        elif line.startswith("connection"):
            # connection: A-B
            right = line.split(":", 1)[1].strip()
            conn = right
            cap = 999999
            if "[" in right and "]" in right:
                conn = right.split("[", 1)[0].strip()
                attrs = right.split("[", 1)[1].split("]", 1)[0]
                attrs_dict = parse_attrs(attrs)
                if "max_link_capacity" in attrs_dict:
                    cap = int(attrs_dict["max_link_capacity"])
            a, b = conn.split("-")
            edges.append((a, b, cap))

    return nb_drones, name_to_pos, name_to_cell, edges


def build_grid(name_to_pos: dict[str, tuple[int, int]],
               name_to_cell: dict[str, Cell]
               ) -> tuple[
                   list[list[Cell]],
                   dict[str, tuple[int, int]],
                   dict[tuple[int, int], str],
               ]:
    """Normalize coordinates and build 2D grid of cells.

    Translates zone coordinates to a grid with minimum (0, 0) origin,
    and creates the reverse mapping from grid positions to zone names.

    Args:
        name_to_pos: Dict mapping zone name to absolute (x, y).
        name_to_cell: Dict mapping zone name to Cell object.

    Returns:
        Tuple of:
        - cells: 2D list of Cell objects indexed by [y][x].
        - name_to_pos: Updated dict with normalized coordinates.
        - pos_to_name: Dict mapping normalized (x, y) tuples back to zone
          names.
    """
    xs: list[int] = [x for x, _ in name_to_pos.values()]
    ys: list[int] = [y for _, y in name_to_pos.values()]

    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)

    width = max_x - min_x + 1
    height = max_y - min_y + 1

    # grid vacía
    cells = [[Cell(Clr.clrs["reset"]) for _ in range(width)]
             for _ in range(height)]

    for name, (x, y) in name_to_pos.items():
        gx = x - min_x
        gy = y - min_y
        cells[gy][gx] = name_to_cell[name]

        name_to_pos[name] = (gx, gy)  # actualizar coords normalizadas

    pos_to_name = {pos: name for name, pos in name_to_pos.items()}

    return cells, name_to_pos, pos_to_name


def build_edges_with_capacity(
    edges: list[tuple[str, str, int]],
    name_to_pos: dict[str, tuple[int, int]]
) -> tuple[
    list[tuple[tuple[int, int], tuple[int, int]]],
    dict[tuple[tuple[int, int], tuple[int, int]], int]
]:
    """Convert named edges to coordinate edges and extract capacity.

    Transforms edges from (name, name, capacity) format to ((x1, y1),
    (x2, y2)) format using the normalized coordinate mapping.

    Args:
        edges: List of (name_a, name_b, capacity) tuples.
        name_to_pos: Dict mapping zone names to normalized (x, y) tuples.

    Returns:
        Tuple of:
        - result: List of ((src_x, src_y), (dst_x, dst_y)) edge tuples.
        - link_capacity: Dict mapping edge tuples to capacity integers.
    """
    result: list[tuple[tuple[int, int], tuple[int, int]]] = []
    link_capacity: dict[tuple[tuple[int, int], tuple[int, int]], int] = {}

    for a, b, cap in edges:
        src = name_to_pos[a]
        dst = name_to_pos[b]
        result.append((src, dst))
        link_capacity[(src, dst)] = cap

    return result, link_capacity


def get_map_data(text: str) -> tuple[list[list[Cell]],
                                     int,
                                     list[tuple[
                                        tuple[int, int], tuple[int, int]]],
                                     dict[tuple[tuple[int, int],
                                                tuple[int, int]], int],
                                     dict[tuple[int, int], str],
                                     dict[tuple[tuple[int, int],
                                                tuple[int, int]], str]]:
    """Complete pipeline: load, validate, convert map file to objects.

    Orchestrates reading and parsing of a map file into high-level network
    structures ready for simulation and planning algorithms.

    Args:
        text: Path to the map file.

    Returns:
        Tuple of:
        - cells: 2D grid of Cell objects.
        - nb_drones: Number of drones.
        - edges: List of coordinate edge tuples.
        - link_capacity: Dict of edge capacities.
        - pos_to_name: Dict mapping coordinates to zone names.
        - connection_by_edge: Dict mapping edge tuples to connection
          names.

    Raises:
        FileNotFoundError: If map file not found.
        ValueError: If map format is invalid.
    """
    nb_drones, name_to_pos, name_to_cell, raw_edges = read_map(text)

    cells, name_to_pos, pos_to_name = build_grid(name_to_pos, name_to_cell)

    edges, link_capacity = build_edges_with_capacity(raw_edges, name_to_pos)

    connection_by_edge: dict[tuple[tuple[int, int], tuple[int, int]], str] = {}
    for a, b, _ in raw_edges:
        connection_by_edge[(name_to_pos[a], name_to_pos[b])] = f"{a}-{b}"

    return (
        cells,
        nb_drones,
        edges,
        link_capacity,
        pos_to_name,
        connection_by_edge,
    )
