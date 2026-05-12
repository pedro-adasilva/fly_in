"""Drone simulation and movement orchestration module.

Executes turn-by-turn drone movement on the map while respecting capacity
constraints, restricted zones, and link capacities. Manages state tracking
(drone positions, deliveries, pending moves) and logging of movements.
"""

from objects import Map, Drone, Cell
from planner import compute_plan


class SimManager:
    """Manages simulation state and executes drone movements turn-by-turn.

    Orchestrates the five-phase movement pipeline: restricted transit
    completion, link capacity filtering, move preselection, destination
    capacity validation, and move application. Tracks drone positions,
    delivery status, and pending moves across time steps. Logs all movements
    to file for analysis.

    Attributes:
        map: Map object defining zones, connections, and capacities.
        drones: List of Drone objects being simulated.
        plan: List of movement sets from planner (indexed by turn).
        turns: Current turn count.
        movements_file: Path to file for logging turn-by-turn movements.
        zone_name_by_pos: Optional dict mapping positions to zone names.
        connection_name_by_edge: Optional dict mapping edges to connection
            names.
        delivered_count: Number of drones that have reached goal.
        pending_moves: Moves deferred due to capacity/conflict to retry.
        transit_drones: Drones currently transiting through restricted zones.
    """

    def __init__(
        self,
        map: Map,
        drones: list[Drone] | None = None,
        zone_name_by_pos: dict[tuple[int, int], str] | None = None,
        connection_name_by_edge: dict[
            tuple[tuple[int, int], tuple[int, int]],
            str,
        ] | None = None,
        movements_file: str = "movements.txt",
    ):
        """Initialize the simulation manager.

        Args:
            map: Map object containing all topology and capacity info.
            drones: List of drone objects. If None, defaults to empty list.
            zone_name_by_pos: Optional mapping of (x, y) to zone names.
            connection_name_by_edge: Optional mapping of edges to
                connection names.
            movements_file: Path to output file for movement logging
                (default "movements.txt").
        """
        self.map = map
        self.drones = drones or []
        self.plan = compute_plan(map)
        self.turns: int = 0
        self.movements_file = movements_file
        self.zone_name_by_pos = zone_name_by_pos or {}
        self.connection_name_by_edge = connection_name_by_edge or {}
        self.delivered_count: int = 0
        self.pending_moves: list[
            tuple[tuple[int, int], tuple[int, int]]
        ] = []
        self.transit_drones: list[
            tuple[Drone, tuple[int, int], tuple[int, int], int]
        ] = []

        # Reset simulation output for a new run.
        with open(self.movements_file, "w", encoding="utf-8"):
            pass

    def _zone_name(self, pos: tuple[int, int]) -> str:
        """Get descriptive name for a zone position.

        Returns the mapped zone name if available, otherwise returns
        coordinate string.

        Args:
            pos: (x, y) coordinate.

        Returns:
            Zone name or "x,y" format string.
        """
        return self.zone_name_by_pos.get(pos, f"{pos[0]},{pos[1]}")

    def _connection_name(
        self,
        src: tuple[int, int],
        dst: tuple[int, int],
    ) -> str:
        """Get descriptive name for a connection edge.

        Returns the mapped connection name if available, otherwise combines
        source and destination zone names.

        Args:
            src: Source position.
            dst: Destination position.

        Returns:
            Connection name or "src_name-dst_name" format string.
        """
        return self.connection_name_by_edge.get(
            (src, dst),
            f"{self._zone_name(src)}-{self._zone_name(dst)}",
        )

    def _write_turn_movements(self, moves: list[str]) -> None:
        """Log movement actions for the current turn to file.

        Appends a single line containing space-separated movement strings
        representing all drone actions in this turn.

        Args:
            moves: List of movement action strings with drone IDs.
        """
        if not moves:
            return
        with open(self.movements_file, "a", encoding="utf-8") as file:
            file.write(" ".join(moves) + "\n")

    def move_drones(self) -> None:
        """Execute one turn of the five-phase drone movement pipeline.

        Processes all drone movements in the following order:
        1. **Restricted Transit**: Complete drones locked in transit.
        2. **Link Capacity**: Filter moves by connection edge capacities.
        3. **Preselection**: Assign available drones to moves, prioritizing
           closer destinations.
        4. **Destination Capacity**: Compute arrival slot availability after
           departures.
        5. **Apply Moves**: Execute validated moves, handling delivery,
           blocking, and queueing.

        Updates drone positions, delivery status, pending moves, and logs all
        movements to file. Increments turn counter unless all drones are
        delivered.
        """
        def get_cell(pos: tuple[int, int]) -> Cell:
            x, y = pos
            return self.map.cells[y][x]

        # True end of simulation: all drones have reached the goal.
        # Don't advance more turns.
        if self.delivered_count >= self.map.num_drones:
            self.pending_moves = []
            self.transit_drones = []
            return

        turn_movements: list[str] = []

        moves_this_turn: list[tuple[tuple[int, int], tuple[int, int]]] = []
        if self.turns < len(self.plan):
            moves_this_turn = self.plan[self.turns]

        raw_moves: list[tuple[tuple[int, int], tuple[int, int]]] = (
            self.pending_moves + moves_this_turn
        )
        self.pending_moves = []

        departure_budget: dict[tuple[int, int], int] = {}
        for src, _ in raw_moves:
            departure_budget[src] = departure_budget.get(src, 0) + 1

        # =========================================
        # 1️⃣ Handle restricted transit (drones "locked" in origin for 1 turn)
        # =========================================

        arrived_this_turn: set[Drone] = set()
        arrivals_by_dst: dict[tuple[int, int], int] = {}
        updated_transit: list[
            tuple[Drone, tuple[int, int], tuple[int, int], int]
        ] = []
        for drone, src, dst, remaining in self.transit_drones:
            if remaining > 0:
                remaining -= 1
                if remaining > 0:
                    turn_movements.append(
                        f"D{drone.id}-{self._connection_name(src, dst)}"
                    )
                    updated_transit.append((drone, src, dst, remaining))
                    continue

            src_cell = get_cell(src)
            dst_cell = get_cell(dst)

            if drone not in src_cell.drones:
                drone.locked_move = None
                continue

            if drone.delivered:
                drone.locked_move = None
                continue

            effective_occupied = len(
                dst_cell.drones) + arrivals_by_dst.get(dst, 0)
            if effective_occupied >= dst_cell.capacity:
                turn_movements.append(
                    f"D{drone.id}-{self._connection_name(src, dst)}"
                )
                updated_transit.append((drone, src, dst, 0))
                continue

            src_cell.drones.remove(drone)
            drone.x, drone.y = dst
            drone.locked_move = None
            dst_cell.drones.append(drone)
            arrived_this_turn.add(drone)
            arrivals_by_dst[dst] = arrivals_by_dst.get(dst, 0) + 1
            turn_movements.append(f"D{drone.id}-{self._zone_name(dst)}")

            if dst == self.map.goal and not drone.delivered:
                drone.delivered = True
                self.delivered_count += 1

        self.transit_drones = updated_transit

        # =========================================
        # 2️⃣ FILTER MOVES BY LINK CAPACITY
        # =========================================
        moves: list[tuple[tuple[int, int], tuple[int, int]]] = []
        used_by_link: dict[tuple[tuple[int, int], tuple[int, int]], int] = {}
        default_link_cap = self.map.num_drones

        for src, dst in raw_moves:
            link = (src, dst)
            cap = self.map.link_capacity.get(link, default_link_cap)
            used = used_by_link.get(link, 0)

            if used >= cap:
                self.pending_moves.append((src, dst))
                continue

            used_by_link[link] = used + 1
            moves.append((src, dst))

        moves_by_src: dict[tuple[int, int], list[tuple[int, int]]] = {}
        for src, dst in moves:
            moves_by_src.setdefault(src, []).append(dst)

        # =========================================
        # 3️⃣ MOVES PRESELECTION (prioritizing moves closer to goal)
        # =========================================
        tentative: list[tuple[Drone, tuple[int, int], tuple[int, int]]] = []

        for src, dsts in moves_by_src.items():
            src_cell = get_cell(src)
            available_drones = [
                drone for drone in src_cell.drones
                if (
                    drone.locked_move is None
                    and drone not in arrived_this_turn
                    and not drone.delivered
                )
            ]
            available = len(available_drones)
            assigned = min(available, len(dsts))
            for i in range(assigned):
                tentative.append((available_drones[i], src, dsts[i]))
            for i in range(assigned, len(dsts)):
                self.pending_moves.append((src, dsts[i]))

        # Process closer moves to the goal first to
        # maximize pipeline effect in bottlenecks.
        gx, gy = self.map.goal
        tentative.sort(
            key=lambda item: abs(item[1][0] - gx) + abs(item[1][1] - gy)
        )

        # =========================================
        # 4️⃣ DESTINATION CAPACITY (DEPARTURES FREE THIS TURN)
        # =========================================
        departures_by_cell: dict[tuple[int, int], int] = {}
        for _, src, dst in tentative:
            if get_cell(dst).zone == "restricted":
                continue
            departures_by_cell[src] = departures_by_cell.get(src, 0) + 1

        arrival_slots: dict[tuple[int, int], int] = {}
        for y, row in enumerate(self.map.cells):
            for x, cell in enumerate(row):
                node = (x, y)
                current = len(cell.drones)
                departures = departures_by_cell.get(node, 0)
                post_departure = current - departures
                arrival_slots[node] = max(0, cell.capacity - post_departure)

        # =========================================
        # 5️⃣ APPLY MOVES
        # =========================================
        for drone, src, dst in tentative:
            src_cell = get_cell(src)
            dst_cell = get_cell(dst)

            counted_departure = dst_cell.zone != "restricted"

            def rollback_departure_slot() -> None:
                if counted_departure:
                    arrival_slots[src] = max(0, arrival_slots.get(src, 0) - 1)

            if drone not in src_cell.drones:
                rollback_departure_slot()
                self.pending_moves.append((src, dst))
                continue

            if drone.locked_move is not None:
                rollback_departure_slot()
                self.pending_moves.append((src, dst))
                continue

            if drone in arrived_this_turn:
                rollback_departure_slot()
                self.pending_moves.append((src, dst))
                continue

            if dst_cell.zone == "blocked":
                rollback_departure_slot()
                continue

            if dst_cell.zone == "restricted":
                drone.locked_move = (src, dst)
                self.transit_drones.append((drone, src, dst, 1))
                turn_movements.append(
                    f"D{drone.id}-{self._connection_name(src, dst)}"
                )
                continue

            if arrival_slots.get(dst, 0) <= 0:
                rollback_departure_slot()
                self.pending_moves.append((src, dst))
                continue

            if len(dst_cell.drones) >= dst_cell.capacity:
                rollback_departure_slot()
                self.pending_moves.append((src, dst))
                continue

            src_cell.drones.remove(drone)
            drone.x, drone.y = dst
            dst_cell.drones.append(drone)
            arrival_slots[dst] -= 1
            turn_movements.append(f"D{drone.id}-{self._zone_name(dst)}")

            if dst == self.map.goal and not drone.delivered:
                drone.delivered = True
                self.delivered_count += 1

        if (not raw_moves and not self.transit_drones
                and not self.pending_moves):
            return

        self._write_turn_movements(turn_movements)
        self.turns += 1

    def print_map(self) -> None:
        """Display current map state with drone count at each cell.

        Prints a grid representation of the map showing:
        - Cell colors (encoded in the Cell object's color/reset attributes).
        - Drone count at each cell (capped by cell capacity for display).
        - Current turn counter.

        Output format: ASCII grid with +---+ borders, color-coded cells, and
        centered drone counts.
        """
        print("\n" * 3)

        displayed: dict[tuple[int, int], int] = {}
        for y, row in enumerate(self.map.cells):
            for x, cell in enumerate(row):
                node = (x, y)
                displayed[node] = min(len(cell.drones), cell.capacity)

        for y, row in enumerate(self.map.cells):
            print("+---" * self.map.width + "+")
            mid: str = "|"
            for x, cell in enumerate(row):
                center: str = ""
                total = displayed[(x, y)]

                if total == 0:
                    center = "   "
                elif total < 10:
                    center = f" {total} "
                else:
                    center = f"{total} "
                mid += f"{cell.color}{center}{cell.reset}|"
            print(mid)
        print("+---" * self.map.width + "+")

        print(f"Turns: {self.turns}\n")
