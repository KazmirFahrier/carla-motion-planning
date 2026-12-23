# CARLA Motion Planning

An autonomous driving motion-planning and control stack for a CARLA simulation scenario. The project combines behavioral planning, local trajectory generation, obstacle collision checking, velocity profiling, and low-level vehicle control to guide an ego vehicle through a structured road environment with stop-line behavior and obstacle avoidance.

This is the final project of the [Motion Planning for Self-Driving Cars](https://www.coursera.org/learn/motion-planning-self-driving-cars) course (University of Toronto, Coursera). The structure, the scenario, and most of the supporting code are the course's starter code. The course author is named in the header of each planner file. The planning functions inside the `TODO: INSERT YOUR CODE` markers are the part completed for the project.

The planner starts from a global waypoint route, selects a short-horizon driving objective, samples multiple candidate local paths, rejects paths that collide with obstacles, assigns a velocity profile, and sends the resulting waypoint stream to a 2D controller for throttle, brake, and steering commands.

## What It Does

- Tracks a global waypoint route in CARLA.
- Stops at configured stop lines before continuing.
- Follows a lead vehicle within a configurable range, using the position and speed that the simulator reports.
- Uses the lower of the two speeds when a lead vehicle is waiting before a stop line.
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
| `tests/test_planning.py` | Checks for the speed profiles, stop-line search, and controller that need no simulator. |

## Requirements

This project uses the CARLA 0.8 Python client (`make_carla_client`, `VehicleControl`, `CarlaSettings`). It does not run on CARLA 0.9 or later, where that API was replaced.

- Python 3 with the packages in `requirements.txt`
- The CARLA simulator package from the course, which holds the matching `PythonClient` folder

`module_7.py` imports `carla` and `live_plotter` from the folder above its own. Both are in the course's `PythonClient` folder, so place this repository inside it:

```text
PythonClient/
  carla/
  live_plotter.py
  carla-motion-planning/
    module_7.py
```

## Running

Start the simulator as a server with a fixed time step. The course's command for Linux is:

```bash
./CarlaUE4.sh /Game/Maps/Course4 -windowed -carla-server -benchmark -fps=30
```

Then run:

```bash
python3 module_7.py
```

The main script uses `waypoints.txt`, `stop_sign_params.txt`, and `parked_vehicle_params.txt` from its own folder. Generated run artifacts are written to `controller_output/`, which is intentionally ignored by git.

## Tests

The tests need NumPy and SciPy only, not CARLA:

```bash
python3 -m unittest tests/test_planning.py
```

## Configuration

Key planning constants live near the top of `module_7.py`:

- `NUM_PATHS` controls how many candidate local paths are sampled.
- `PATH_OFFSET` controls lateral spacing between candidate path goals.
- `BP_LOOKAHEAD_BASE` and `BP_LOOKAHEAD_TIME` set behavioral-planner lookahead.
- `LEAD_VEHICLE_LOOKAHEAD` controls when lead-vehicle following is enabled.
- `A_MAX`, `SLOW_SPEED`, and `STOP_LINE_BUFFER` shape velocity profiles.
- `LP_FREQUENCY_DIVISOR` lets the local planner run slower than the controller loop.

Plotting behavior can be changed in `options.cfg`.

## Known Limits

- The braking gains and the 35 m following distance were checked on a simple vehicle model, not in CARLA.
- `PATH_SELECT_WEIGHT` of 10 makes the planner take the widest free path around the parked car.
- The planner has no map of the road edges or of other lanes.
- Only the parked car is checked for collisions. The lead vehicle is handled through speed.
- The 35 m following distance does not depend on speed, so the car stays more than 20 m behind slow traffic.
- The curvature limit of 0.5 per meter is looser than a real car can steer.

## Outputs

During a run, the simulation records:

- The followed trajectory.
- Collision count information.
- Live plots for trajectory tracking, selected local paths, and planning diagnostics when enabled.

These outputs are generated artifacts and are not stored in the repository.

## Implementation Notes

The local planner operates in the vehicle frame when generating candidate paths, then transforms valid paths back into the global frame for collision checking and controller tracking. The velocity planner reuses the previous trajectory to estimate open-loop speed between planning cycles, which helps keep replanning smooth when the local planner runs at a lower frequency than the controller.

The low-level controller receives a dense interpolated waypoint list from the selected local path. This keeps the controller focused on short-horizon tracking while the planning modules handle stop behavior, obstacle avoidance, and velocity decisions.
