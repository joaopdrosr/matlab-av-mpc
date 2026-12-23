# MATLAB AV MPC

A model predictive control stack for autonomous vehicles, written in MATLAB and validated in the CARLA simulator. MATLAB runs the whole control pipeline; Python is only used to talk to CARLA, to manage the traffic around the ego vehicle and to predict where that traffic goes.

## What this is

The project is a two-layer MPC controller for a passenger car driving on a highway-like route (Town04 in CARLA):

- **Path planner** — a mixed-integer QP that runs at 5 Hz. It looks ahead, detects the vehicles around the ego, and plans a lane-keeping / lane-change path that avoids obstacles. The planner works in Frenet coordinates along a reference path.
- **Trajectory tracker** — a linear MPC that runs at 50 Hz. It follows the path produced by the planner, using a dynamic bicycle model linearized around the car's current speed. The output is an acceleration and a steering command that get mapped to CARLA throttle/brake/steer.

Both controllers live in the repo root (`PathPlanningMPC.m`, `TrajectoryTrackingMPC.m`) and share the vehicle models under `vehicle_models/`.

## A few design notes

- **Frenet coordinates everywhere.** The ego state and the obstacles are projected onto a reference path using MATLAB's Navigation Toolbox (`referencePathFrenet`, `global2frenet`). The planner and tracker both work in this frame, which keeps the problem well-conditioned along curved roads.
- **Obstacle responsibility policy.** The ego only treats other vehicles as obstacles if they are ahead and in a nearby lane (ego lane plus one lane on each side). Vehicles behind in the same lane are assumed to be responsible for avoiding the ego, so they're never fed to the planner. This avoids the planner trying to "dodge" cars that are already behind it.

- **Predicted obstacles.** Trajectron++ samples 1,000 futures for each nearby car. The planner sees one box per car, and the box grows over the 2 s horizon. `PREDICTOR_BOUND` in `config/settings.m` sets how big it is:
  - `'samples'`: covers all the futures. `PREDICTOR_COVERAGE` leaves out the most extreme ones if you set it below 1.
  - `'gaussian'`: a chance constraint. Each side is at `mean ± z*std` of the futures, with `z = norminv(1 - PREDICTOR_RISK)`.
  - `'cvar'`: an empirical CVaR constraint. Each side is at the mean of the worst `PREDICTOR_RISK` share of the futures.

  The risk level holds for each side, each car and each step. It is not shared between them. Set `USE_PREDICTOR = false` to go back to constant acceleration. The `yalmip` planner does not use the growing box: it only looks at the nearest car's current position.

## Project layout

```
main.m                          # entry point: sets up CARLA, controllers, then runs the loop
config/settings.m               # all tunable parameters in one place
src/
  control/                      # planner and tracker setup (discrete matrices, QP weights)
  dynamics/                     # bicycle model wrapper
  estimation/                   # RLS estimator class
  planning/                     # reference path + velocity profile
  simulation/                   # CARLA client, scenario, runner loop, logging
controllers/                    # QP matrices and solvers for both MPCs
vehicle_models/                 # dynamic bicycle model + linearization
traffic_manager.py              # Python traffic controller (called from MATLAB)
trajectory_predictor.py         # boxes around the cars' predicted futures (called from MATLAB)
trajectron_client.py            # client for the Trajectron++ server (copied from trajectron-api)
data/                           # output logs (gitignored)
```

## Dependencies

- **MATLAB** with the Navigation, Control System, and Optimization toolboxes (64-bit).
- **CARLA 0.9.15** running at `localhost:2000`.
- **conda** (Miniconda or Anaconda) to create the Python environment.
- **Python 3.9** inside the conda env. This version satisfies both the CARLA 0.9.15 package and MATLAB's supported Python versions.

- The **trajectron-api** project, which runs the prediction model in its own process.

The Python side only needs two packages: `carla==0.9.15` and `numpy` (both in `requirements.txt`).

## Setup

### 1. Create the conda environment

Open a terminal (any OS) and run:

```bash
conda create -n matlab-av-mpc python=3.9
conda activate matlab-av-mpc
```

### 2. Install the Python dependencies

With the environment active:

```bash
pip install -r requirements.txt
```

Check that everything is there:

```bash
pip list
```

You should see `carla` and `numpy` in the output.

### 3. Point MATLAB at the conda environment's Python

MATLAB talks to Python through its interface (`py.carla.*`, `py.importlib`), and it uses whichever Python interpreter is configured via `pyenv`. This must point at the conda environment you just created — **not** the system Python.

Do this in MATLAB, in a fresh session, **before** running anything that uses `py.*`:

- **Windows:**

  ```matlab
  pyenv('Version', 'C:\Users\<you>\miniconda3\envs\matlab-av-mpc\python.exe')
  ```

- **Linux:**

  ```matlab
  pyenv('Version', '/home/<you>/miniconda3/envs/matlab-av-mpc/bin/python')
  ```

Replace `<you>` with your username (and adjust `miniconda3` if you use Anaconda or installed conda elsewhere). To find the exact path, activate the env in a terminal and run `where python` (Windows) or `which python` (Linux).

Verify the setup took:

```matlab
pyenv                                  % Version must show the conda env's python
py.importlib.import_module('carla')
py.importlib.import_module('numpy')
```

No errors means MATLAB is using the right interpreter. Note that `pyenv` can only be changed while no Python process is running, so set it at the start of a fresh MATLAB session and don't switch interpreters mid-session.

### 4. Start the CARLA server

- **Windows:**

  ```bash
  ./CarlaUE4.exe -quality-level=Low -world-port=2000
  ```

- **Linux:**

  ```bash
  ./CarlaUE4.sh -quality-level=Low -world-port=2000
  ```

### 5. Start the prediction server

In the `trajectron-api` folder, in its own terminal:

```bash
uv run trajectron-server
```

Skip this if `USE_PREDICTOR = false`.

### 6. Run the simulation

In MATLAB, add the repo to the path and run:

```matlab
main
```

The simulation runs until the ego reaches the end of the route (or `MAX_SIM_STEPS` is hit). Logs are written to `data/` — reference vs. actual trajectory, control inputs, velocities, tracking errors, and detected obstacles.

## Troubleshooting

- **`pyenv` reports that the Python interface is not supported** — install the MATLAB Python Interface support package:
  ```matlab
  matlab.supportPackageInstaller('PythonInterface')
  ```

- **`py.importlib.import_module('carla')` fails even though `pip list` shows it** — you most likely installed the packages into a different environment than the one `pyenv` points at. Re-check that the conda env is active in the terminal where you ran `pip install`, and that the `pyenv` path matches that env.

- **MATLAB says it can't load the Python interpreter** — make sure your MATLAB is 64-bit and the conda Python is 3.9 (the version CARLA 0.9.15 and MATLAB both support). Using a Python version outside the range supported by your MATLAB release causes this.

- **`ConnectionRefusedError` at startup** — the prediction server is not running (step 5).

## Tuning

Everything is in `config/settings.m`: sample times, horizons, MPC weights, control limits, obstacle detection ranges, and the RLS parameters. The planner and tracker sample times are derived from `FIXED_DELTA_SECONDS`, so changing the CARLA step automatically scales the tick counts.