# CARLA Motion Planning

Motion-planning and control stack for a CARLA driving scenario with stop-line handling, obstacle-aware local planning, velocity profiling, and low-level waypoint tracking.

## Project Contents

- `module_7.py` - CARLA simulation client and planning/control integration loop.
- `behavioural_planner.py` - lane following, stop-line, and lead-vehicle state machine.
- `local_planner.py` - goal-state sampling and local path generation.
- `path_optimizer.py` - polynomial spiral optimizer for candidate paths.
- `collision_checker.py` - obstacle collision checks and best-path selection.
- `velocity_planner.py` - stop, follow, and nominal velocity profile generation.
- `controller2d.py` - throttle, brake, and steering controller.
- `waypoints.txt`, `stop_sign_params.txt`, `parked_vehicle_params.txt` - scenario inputs.

## Usage

Run the planner inside a compatible CARLA Python client environment:

```bash
python3 module_7.py
```

The simulation writes generated trajectory and collision outputs to `controller_output/`, which is ignored by git.
