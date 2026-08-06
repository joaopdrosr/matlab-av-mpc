# AV MPC Control — MATLAB Core

MATLAB-driven co-simulation pipeline for autonomous vehicle control with CARLA. This folder is a copy of `python_port/` with the **core simulation code ported to MATLAB**. MATLAB is the main driver; Python is called only for CARLA I/O.

## Architecture

```text
python_port_matlab_core/
├── main.m                          # MATLAB entry point (replaces main.py)
├── config/
│   └── settings.m                  # Configuration (replaces settings.py)
├── src/
│   ├── control/
│   │   ├── planner_setup.m         # PathPlanningMPC setup (native MATLAB)
│   │   └── tracking_setup.m        # TrajectoryTrackingMPC setup (native MATLAB)
│   ├── dynamics/
│   │   └── bicycle_model.m         # Wrapper for lin_dynamic_bicycle_frenet.m
│   ├── estimation/
│   │   └── RLS.m                   # Recursive Least Squares estimator class
│   ├── planning/
│   │   ├── reference_path.m        # referencePathFrenet + waypoint building
│   │   └── velocity_profile.m      # Curvature-based velocity profile
│   └── simulation/
│       ├── carla_client.m          # CARLA world setup via py.carla.*
│       ├── scenario.m              # Ego vehicle spawn + physics config
│       ├── runner.m                # Main simulation loop (planner + MPC + control)
│       └── logging_utils.m         # Log initialization and file saving
├── data/                           # Output logs directory
└── README.md
```

## Key Design: MATLAB as Main Driver

| Component | Python Port | MATLAB Core |
|---|---|---|
| **Entry point** | `main.py` (Python) | `main.m` (MATLAB) |
| **Frenet coordinates** | `matlab_frenet.py` → calls MATLAB engine | `referencePathFrenet` / `global2frenet` / `interpolate` (native MATLAB) |
| **Path planner** | `matlab_wrappers.py` → calls MATLAB engine | `PathPlanningMPC` class (native MATLAB) |
| **Trajectory tracker** | `matlab_wrappers.py` → calls MATLAB engine | `TrajectoryTrackingMPC` class (native MATLAB) |
| **Dynamics** | `bicycle_model.py` (CasADi) | `lin_dynamic_bicycle_frenet.m` (numerical linearization) |
| **RLS estimator** | `rls.py` (Python) | `RLS.m` (MATLAB class) |
| **CARLA I/O** | Direct `carla` Python module | `py.carla.*` (Python engine from MATLAB) |
| **Traffic** | `traffic.py` (Python) | `traffic_manager.py` via `py.importlib` |

### What was eliminated

The Python wrappers `matlab_frenet.py` and `matlab_wrappers.py` are **no longer needed** in the MATLAB core because:
- `matlab_frenet.py` was a Python wrapper around MATLAB's Frenet API — in the MATLAB core, these functions are called directly
- `matlab_wrappers.py` was a Python wrapper around MATLAB controller classes — in the MATLAB core, these classes are instantiated directly

## Reused MATLAB Code (from repo root)

The MATLAB core reuses existing code from the repository root:
- `PathPlanningMPC.m` — MIQP path planner class
- `TrajectoryTrackingMPC.m` — Linear MPC tracker class
- `controllers/path_planning/` — QP matrices and solver for the planner
- `controllers/trajectory_tracking/` — QP matrices and solver for the tracker
- `vehicle_models/dynamic_bicycle_frenet.m` — Dynamic bicycle model in Frenet frame
- `vehicle_models/lin_dynamic_bicycle_frenet.m` — Numerical linearization
- `traffic_manager.py` — Python traffic manager (called from MATLAB via `py.importlib`)

## Simulation Loop

The `runner.m` function implements the main loop, mirroring `python_port/src/simulation/runner.py`:

1. **Every `planner_steps` ticks** (dt = 0.2s):
   - Read ego state from CARLA → convert to Frenet (MATLAB `global2frenet`)
   - Detect obstacles from traffic → build obstacle struct array
   - Solve MIQP path planner (`PathPlanningMPC.solve`)
   - Resample planner output to MPC resolution (spline interpolation)

2. **Every `mpc_steps` ticks** (dt = 0.04s):
   - Read ego state from CARLA → convert to Frenet
   - Build tracker reference (curvature, velocity, lateral error, heading error)
   - Update RLS tire parameter estimator
   - Solve tracking MPC (`TrajectoryTrackingMPC.solve`)

3. **Every tick** (dt = 0.01s):
   - Convert MPC output to CARLA control (throttle, brake, steer)
   - Apply control to ego vehicle via `vehicle.apply_control()`

## Prerequisites

- **MATLAB** with:
  - Navigation Toolbox (for `referencePathFrenet`, `global2frenet`, `interpolate`)
  - Control System Toolbox (for `ss`, `c2d`)
  - Optimization Toolbox (for `quadprog` used by MPC solvers)
- **Python** with:
  - CARLA PythonAPI (`carla` module) on the Python path
  - `numpy` (used by `traffic_manager.py`)
- **CARLA** 0.9.16+ running and accessible at `localhost:2000`

## How to Run

1. Start CARLA server:
   ```bash
   # In CARLA root
   ./CarlaUE4.sh -quality-level=Low -world-port=2000
   ```

2. In MATLAB, navigate to the `python_port_matlab_core` folder and run:
   ```matlab
   main
   ```

## Configuration

All parameters are in `config/settings.m`. Key settings:

| Parameter | Value | Description |
|---|---|---|
| `CARLA_HOST` | `localhost` | CARLA server host |
| `CARLA_PORT` | `2000` | CARLA server port |
| `CARLA_MAP` | `Town04` | CARLA map name |
| `FIXED_DELTA_SECONDS` | `0.01` | CARLA simulation step (s) |
| `VX_REF` | `90/3.6` | Target speed (m/s) |
| `TOTAL_LENGTH` | `3010` | Route length (m) |
| `DT_PLANNER` | `0.2` | Planner sample time (s) |
| `DT_MPC` | `0.04` | MPC sample time (s) |
| `N_planner` | `10` | Planner prediction horizon |
| `mpc_horizon` | `30` | Tracker prediction horizon |

## Outputs

| File | Content |
|---|---|
| `traj_ref.txt` | Reference trajectory [x, y, yaw] |
| `traj_veh.txt` | Vehicle trajectory [x, y] |
| `control_inputs_dynamic.txt` | Applied [accel, steer] commands |
| `velocity_logs.txt` | [time, vx, vx_ref] |
| `tracking_logs.txt` | [time, ye, epsi] |
| `obstacle_log.txt` | Detected obstacles per frame |
| `debug_state_log.txt` | Planner vs. ego state debug |
| `Y_ref.txt` | Tracking reference matrix |

## Comparison with `python_port/`

The `python_port/` folder (original, preserved) uses Python as the main driver:
- `main.py` runs the simulation loop in Python
- `matlab_frenet.py` calls MATLAB for Frenet conversions
- `matlab_wrappers.py` calls MATLAB for controller solves
- Python fallbacks exist (`CollisionMIQPMPC`, `LinearMPC`, CommonRoad CLCS)

The `python_port_matlab_core/` folder (this copy) uses MATLAB as the main driver:
- `main.m` runs the simulation loop in MATLAB
- Frenet conversions are native MATLAB calls
- Controller solves are native MATLAB class method calls
- No Python fallbacks needed — everything runs in MATLAB
- Python is called only for CARLA I/O (`py.carla.*`, `traffic_manager.py`)