"""Initialize drone simulation infrastructure from a map file.

This module handles the setup phase: parsing map data, creating drone objects,
building the network graph, and initializing the simulation manager with all
required state.
"""

from simulator import SimManager


def init_simulation(text: str = "") -> SimManager:
    """Initialize and return a fully configured simulation manager.

    Parses the input map file, constructs the network topology, creates drone
    objects, and builds the simulation environment. All drones start at the
    start_hub position.

    Args:
        text: Path to the map file (default empty string).

    Returns:
        SimManager: Initialized simulation manager with map, drones, and plan
            computation already performed.

    Raises:
        FileNotFoundError: If the map file does not exist.
        ValueError: If the map format is invalid or parsing fails.
    """

    from objects import Map, Drone
    from simulator import SimManager
    from parsing import get_map_data

    try:
        (
            cells,
            num_drones,
            connections,
            link_capacity,
            zone_name_by_pos,
            connection_name_by_edge,
        ) = get_map_data(text)
    except Exception:
        raise

    drones: list[Drone] = [Drone(i + 1) for i in range(num_drones)]

    map: Map = Map(cells, connections, num_drones, link_capacity)

    for drone in drones:
        drone.x, drone.y = map.start
        cells[drone.y][drone.x].drones.append(drone)

    sim_manager: SimManager = SimManager(
        map,
        drones,
        zone_name_by_pos=zone_name_by_pos,
        connection_name_by_edge=connection_name_by_edge,
    )

    return sim_manager
