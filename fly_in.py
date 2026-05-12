"""Main entry point for the Fly In drone pathfinding simulation system.

This module initializes a multi-drone simulation, computes optimal routing
plans using maximum flow algorithms, and provides real-time visualization
and movement control through an interactive terminal interface.
"""

from init import init_simulation
from simulator import SimManager
from parsing import validate_map_input


def main() -> None:
    """Run the interactive drone delivery simulation.

    Loads a map file, validates it, initializes the simulation environment
    with drones and compute their optimal flow plan. Provides an interactive
    loop for advancing the simulation step-by-step, with visualization of
    drone positions and zone capacities. Displays error messages if the map
    is invalid or no feasible plan exists.

    Raises:
        Exception: If the map file cannot be parsed or contains invalid syntax.
    """

    text: str = "tools/maps/easy/01_linear_path.txt"

    try:
        validate_map_input(text)
    except Exception as error:
        print(f"Map parsing error: {error}")
        return

    sim_manager: SimManager = init_simulation(text)

    if sim_manager.map.num_drones > 0 and len(sim_manager.plan) == 0:
        print(
            "No feasible plan found for this map with max_T = 100."
        )
        return

    sim_manager.print_map()
    while True:
        print("Press Enter to move drones.\nPress ESC and Enter to exit.")
        print("\n" * 3)
        key = input()
        if key == '\x1b':  # ESC key
            break
        elif key == '':  # Enter key
            sim_manager.move_drones()
            sim_manager.print_map()
            if sim_manager.delivered_count >= sim_manager.map.num_drones:
                print("All drones delivered. Simulation finished.")
                break
        else:
            sim_manager.print_map()
            print("Invalid input!")


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"An error occurred: {e}")
