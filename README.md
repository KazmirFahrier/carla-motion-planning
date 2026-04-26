# CARLA Motion Planning

An autonomous driving motion-planning and control stack for a CARLA simulation scenario. The project combines behavioral planning, local trajectory generation, obstacle collision checking, velocity profiling, and low-level vehicle control to guide an ego vehicle through a structured road environment with stop-line behavior and obstacle avoidance.

The planner starts from a global waypoint route, selects a short-horizon driving objective, samples multiple candidate local paths, rejects paths that collide with obstacles, assigns a velocity profile, and sends the resulting waypoint stream to a 2D controller for throttle, brake, and steering commands.

## What It Does

- Tracks a global waypoint route in CARLA.
- Stops at configured stop lines before continuing.
- Detects and reacts to a lead vehicle within a configurable lookahead range.
- Generates laterally offset candidate paths around the lane centerline.
- Uses polynomial spiral optimization to produce smooth local trajectories.
- Checks candidate paths against obstacle boundaries using circular vehicle approximations.
- Selects the best feasible path based on centerline tracking and obstacle clearance.
- Builds velocity profiles for normal driving, stopping, and lead-vehicle following.
- Converts local plans into controller waypoints for closed-loop vehicle control.

## Planning Pipeline

1. `module_7.py` reads the CARLA state, scenario inputs, vehicle feedback, and obstacle data.
2. `BehaviouralPlanner` chooses the driving state: lane following, decelerating to a stop, or waiting at a stop.
3. `LocalPlanner` samples a set of goal states around the current target waypoint.
4. `PathOptimizer` fits polynomial spiral paths to each sampled goal.
5. `CollisionChecker` removes paths that intersect static obstacles.
6. `VelocityPlanner` assigns speeds along the selected path.
7. `Controller2D` tracks the generated waypoints with throttle, brake, and steering commands.

## Repository Contents

| File | Purpose |
| --- | --- |
| `module_7.py` | CARLA client loop and integration point for planning, control, plotting, and output logging. |
| `behavioural_planner.py` | High-level state machine for lane following, stop-line handling, and lead-vehicle following. |
| `local_planner.py` | Goal-state sampling, local-frame conversion, path planning, and path transforms. |
| `path_optimizer.py` | Polynomial spiral optimization and path sampling utilities. |
| `collision_checker.py` | Collision detection against obstacle point clouds and best-path selection. |
| `velocity_planner.py` | Speed-profile generation for nominal driving, stopping, and following. |
| `controller2d.py` | Low-level longitudinal and lateral controller for waypoint tracking. |
| `cutils.py` | Small helper for persistent controller variables. |
| `waypoints.txt` | Global reference route with target speeds. |
| `stop_sign_params.txt` | Stop-line coordinates for the scenario. |
| `parked_vehicle_params.txt` | Static obstacle configuration. |
| `options.cfg` | Runtime plotting configuration. |

## Requirements

This project is designed for the classic CARLA Python client API used by the included simulation script. It also uses:

- Python 3
- NumPy
- SciPy
- Matplotlib
- CARLA Python client modules available on `PYTHONPATH`

The script expects CARLA to be running and reachable by the client before launch.

## Running

Start the compatible CARLA simulator, then run:

```bash
python3 module_7.py
```

The main script uses `waypoints.txt`, `stop_sign_params.txt`, and `parked_vehicle_params.txt` from the repository root. Generated run artifacts are written to `controller_output/`, which is intentionally ignored by git.

## Configuration

Key planning constants live near the top of `module_7.py`:

- `NUM_PATHS` controls how many candidate local paths are sampled.
- `PATH_OFFSET` controls lateral spacing between candidate path goals.
- `BP_LOOKAHEAD_BASE` and `BP_LOOKAHEAD_TIME` set behavioral-planner lookahead.
- `LEAD_VEHICLE_LOOKAHEAD` controls when lead-vehicle following is enabled.
- `A_MAX`, `SLOW_SPEED`, and `STOP_LINE_BUFFER` shape velocity profiles.
- `LP_FREQUENCY_DIVISOR` lets the local planner run slower than the controller loop.

Plotting behavior can be changed in `options.cfg`.

## Outputs

During a run, the simulation records:

- The followed trajectory.
- Collision count information.
- Live plots for trajectory tracking, selected local paths, and planning diagnostics when enabled.

These outputs are generated artifacts and are not stored in the repository.

## Implementation Notes

The local planner operates in the vehicle frame when generating candidate paths, then transforms valid paths back into the global frame for collision checking and controller tracking. The velocity planner reuses the previous trajectory to estimate open-loop speed between planning cycles, which helps keep replanning smooth when the local planner runs at a lower frequency than the controller.

The low-level controller receives a dense interpolated waypoint list from the selected local path. This keeps the controller focused on short-horizon tracking while the planning modules handle stop behavior, obstacle avoidance, and velocity decisions.
