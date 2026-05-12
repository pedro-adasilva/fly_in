# Custom Maps (learning-focused)

These maps are designed to make algorithm behavior easier to observe in specific situations.

## Included scenarios

- `01_short_bottleneck_vs_long_highway.txt`
  - Two main paths from `start` to `goal`.
  - A short route with a strong bottleneck.
  - A longer route with much higher throughput.

- `02_restricted_shortcut_vs_priority_express.txt`
  - A short route that crosses restricted zones (slower traversal).
  - A longer route that uses priority zones with better flow.

- `03_merge_pressure_balancer.txt`
  - Many branches converge into one tight merge node.
  - Useful to see queue pressure and balancing effects.

- `04_single_gate_vs_parallel_gates.txt`
  - One direct path through a single gate with capacity 1.
  - Alternative path with multiple parallel gates for higher capacity.

- `05_dead_end_trap_vs_reliable_corridor.txt`
  - Includes deceptive dead-end branches.
  - Also includes a stable medium-capacity corridor to the goal.

## Tip

Change the map path in `fly_in.py` and run `make run`.
