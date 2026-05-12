*This project has been created as part of the 42 curriculum by pearredo.*

## Description

**Fly In** is an advanced multi-drone pathfinding and simulation system designed to efficiently route multiple drones from a source hub to a destination hub through a complex network with capacity constraints. The project models real-world logistics challenges where multiple autonomous agents must navigate through zones with different properties (normal, restricted, priority, and blocked areas) while respecting per-node and per-link capacity limits.

### Project Goal

The primary objective is to solve the **multi-commodity flow problem** with time dimension—calculating optimal drone routes that:
- Maximize throughput while respecting all capacity constraints
- Handle restricted zones where drones must follow stricter rules (e.g., longer travel times)
- Prioritize certain paths when available
- Manage blocked zones that are completely impassable
- Simulate real-time drone movements and validate flow feasibility

### Key Features

- **Maximum Flow Algorithm**: Uses the Dinic algorithm to compute optimal flow through the network
- **Multi-Zone Support**: Supports normal, restricted (higher latency), priority, and blocked zones
- **Real-Time Simulation**: Interactive step-by-step drone movement visualization
- **Capacity Management**: Enforces per-node and per-link capacity constraints with intelligent reservation system
- **Comprehensive Validation**: Pre-execution map validation to catch format inconsistencies
- **Movement Logging**: Detailed tracking of drone movements across zones and connections
- **Rich Terminal Visualization**: Color-coded display showing drone positions, zone types, and static routing

## Instructions

### Installation

1. **Ensure Python 3.9+ is installed**:
   ```bash
   python3 --version
   ```

2. **Set up the virtual environment and install dependencies** (automatic with Makefile):
   ```bash
   make install
   ```
   
   Or manually:
   ```bash
   python3 -m venv .venv
   source .venv/bin/activate
   pip install -r requirements.txt
   ```

### Running the Simulation

Start a drone delivery simulation on a sample map:
```bash
make run
```

This will:
- Load the default test map (`tools/maps/easy/02_simple_fork.txt`)
- Initialize the drone simulation with the computed optimal flow plan
- Display the map and continuously prompt for movement commands

**Simulation Controls**:
- Press **Enter** to advance drones one step along their planned paths
- Press **ESC** then **Enter** to exit the simulation
- The simulation terminates automatically when all drones reach the destination

### Running Specific Maps

To run a different map, modify the `text` variable in `fly_in.py`:
```python
text: str = "tools/maps/medium/01_dead_end_trap.txt"
```

Then run:
```bash
make run
```

### Map Validation Limits

Before simulation, each map is validated. A map is considered valid only if it satisfies all of the following:

- First non-comment line must be `nb_drones: <positive_integer>`.
- `nb_drones` maximum accepted value: **99**.
- Exactly one `start_hub` and exactly one `end_hub`.
- Maximum number of zones (`start_hub`, `end_hub`, `hub`): **500**.
- Maximum number of connections: **2000**.
- Maximum map span by coordinates:
   - width (`max_x - min_x + 1`) <= **300**
   - height (`max_y - min_y + 1`) <= **300**
- Zone names must be unique and cannot contain spaces or `-`.
- Connections must reference previously defined zones.
- Duplicate connections are not allowed (A-B is considered the same as B-A).
- Zone metadata:
   - `zone` must be one of: `normal`, `blocked`, `restricted`, `priority`
   - `max_drones`, if present, must be a positive integer
- Connection metadata:
   - `max_link_capacity`, if present, must be a positive integer

If any rule fails, parsing stops with a line-specific validation error.

### Available Test Maps

The project includes maps of varying difficulty:

**Easy**:
- `01_linear_path.txt` - Simple straight-line path
- `02_simple_fork.txt` - Basic branching network
- `03_basic_capacity.txt` - Introduces capacity constraints

**Medium**:
- `01_dead_end_trap.txt` - Maps with dead ends requiring backtracking
- `02_circular_loop.txt` - Circular network topologies
- `03_priority_puzzle.txt` - Zones with priority flags

**Hard**:
- `01_maze_nightmare.txt` - Complex maze-like structures
- `02_capacity_hell.txt` - Severe capacity constraints
- `03_ultimate_challenge.txt` - Combination of all constraints

**Challenger**:
- `01_the_impossible_dream.txt` - Extreme test case

### Debugging and Linting

Run the debugger:
```bash
make debug
```

Validate code quality:
```bash
make lint          # Standard linting with type checking
make lint-strict   # Strict Mypy validation
```

### Clean Up

Remove virtual environment and cache files:
```bash
make clean
```

## Algorithm and Implementation Strategy

### Core Algorithm: Maximum Flow with Time Dimension

The project employs the **Dinic algorithm** to solve the maximum flow problem in a time-expanded network graph:

1. **Network Construction**:
   - Each network node is expanded into two states: "in" (node, t, "in") and "out" (node, t, "out")
   - Edges model both spatial movement (between zones) and temporal progression (time steps)
   - Capacity constraints are modeled as:
     - **Node capacity**: Maximum drones per zone at any time step
     - **Link capacity**: Maximum drones on a connection per time step
     - **Time expansion**: Each drone transitions through discrete time steps, ensuring deterministic movement

2. **Zone Handling**:
   - **Normal zones**: Drones traverse in one time step (direct edge capacity = link capacity)
   - **Restricted zones**: Drones must occupy for two consecutive time steps (modeled with split "in"→intermediate→"out" states)
   - **Priority zones**: Marked for preference in flow selection (used during tie-breaking)
   - **Blocked zones**: Completely excluded from the network (capacity = 0)

3. **Dinic Algorithm Implementation**:
   - **BFS Phase**: Constructs level graph to identify shortest augmenting paths
   - **DFS Phase**: Finds blocking flows by saturating edges along paths to sink
   - **Complexity**: O(V² · E) per iteration, efficient for sparse logistics networks

4. **Plan Extraction**:
   - Once maximum flow is computed, the algorithm extracts individual drone paths from the residual graph
   - Each drone receives an ordered sequence of (zone, time_slot) pairs
   - Reservations prevent simultaneous link-capacity conflicts

### Implementation Highlights

- **Strict Type Annotations**: Full mypy strict mode compliance for reliability
- **Pre-Execution Validation**: `validate_map_input()` performs comprehensive syntax and semantic checks:
  - Validates metadata syntax and zone names
  - Ensures unique start/end hubs
  - Detects duplicate connections and capacity mismatches
  - Returns clear line-number errors for user feedback

- **Reservation System**: Prevents over-allocation of capacities:
  - When extracting plans, departures from source zones immediately free capacity slots
  - Prevents race conditions in multi-drone transit

- **Deferred Movement Handling**: If a planned move cannot execute (capacity exhausted), it remains in the pending queue for retry on the next simulation turn

- **Movement Logging**: All drone transitions are written to `movements.txt` with zone-aware naming:
  - Format: `D<drone_id>-<zone_name>` for zone occupancy
  - Format: `D<drone_id>-<connection_name>` for restricted zone transit tracking

## Visual Representation and User Experience

### Terminal-Based Visualization

The simulator renders the network as a color-coded 2D grid, where each cell represents a network zone.

**Drone Representation**:
- A number indicates the count of drones currently occupying a zone.

**Visual Features Enhancing User Experience**:

- **Real-Time Flow Visualization**: Watch as drones follow the computed maximum flow paths, validating that the algorithm respects all constraints
- **Color Semantics**: Intuitive color coding allows users to quickly identify zone types without consulting legend
- **Grid-Based Layout**: Spatial relationships in the 2D grid mirror the logical network topology, making path tracing straightforward

### Anti-Patterns Avoided

- **Capacity Violations**: Uses local capping to ensure display never misrepresents true capacity constraints
- **Stale Movement Data**: Clears completed drones from tracking immediately—no phantom entries in logs

## Resources

- [Python Type Hints and Type Checking](https://docs.python.org/3/library/typing.html)
- [MyPy Type Checker Documentation](https://mypy.readthedocs.io/)
- [Flake8 Style Guide](https://flake8.pycqa.org/)

### AI Assistance Used

AI was leveraged for the following tasks and components:

- **Typing and Mypy Validation**: Type annotation strategies and mypy strict-mode compliance checking
- **Algorithm Pseudocode Review**: Verification of Dinic algorithm implementation correctness
- **Testing Strategy**: Generating diverse test cases and edge-case scenarios (restricted zones, dead ends, capacity conflicts)
- **Documentation and Comments**: Drafting clear docstrings explaining algorithm phases and parameter constraints
- **Debugging Support**: Tracing execution flows for concurrent drone movement and reservation conflicts
- **Refactoring Guidance**: Extracting plan logic from residual graph traversal