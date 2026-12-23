% main.m  MATLAB core entry point for the AV MPC simulation.
%
%   This script is the MATLAB equivalent of python_port/main.py.
%   MATLAB is the main driver:
%     - Core logic (Frenet, controllers, dynamics, RLS) runs natively in MATLAB
%     - CARLA I/O (world, vehicle, traffic) is accessed via py.carla.*
%
%   The existing MATLAB classes (PathPlanningMPC, TrajectoryTrackingMPC,
%   vehicle_models/, controllers/) are reused directly -- no Python wrappers
%   (matlab_frenet.py, matlab_wrappers.py) are needed.

clc; clear; close all;

%% =========================================================
%  SETUP PATHS
%% =========================================================
% Add this folder and subfolders to MATLAB path
repo = fileparts(mfilename('fullpath'));
this_dir = repo;
addpath(genpath(fullfile(this_dir, 'config')));
addpath(genpath(fullfile(this_dir, 'src')));

% Add local MATLAB controllers and vehicle_models (self-contained project)
addpath(genpath(fullfile(this_dir, 'controllers')));
addpath(genpath(fullfile(this_dir, 'vehicle_models')));
addpath(this_dir);  % for PathPlanningMPC.m, TrajectoryTrackingMPC.m

%% =========================================================
%  LOAD SETTINGS
%% =========================================================
s = settings();
fprintf('=== AV MPC Control - MATLAB Core ===\n');
fprintf('Map: %s, VX_REF: %.1f m/s, Total length: %.0f m\n', ...
    s.CARLA_MAP, s.VX_REF, s.TOTAL_LENGTH);

%% =========================================================
%  1. CARLA WORLD SETUP
%% =========================================================
[client, world, sim_settings] = carla_client(s);
spectator = world.get_spectator();

% Cleanup object to restore settings on exit
original_settings = world.get_settings();
cleanup_settings = onCleanup(@() restore_carla_settings(world, original_settings));

%% =========================================================
%  2. SCENARIO: EGO VEHICLE + REFERENCE PATH
%% =========================================================
[vehicle, spawn] = scenario(world, s);
cleanup_vehicle = onCleanup(@() destroy_actor(vehicle));

[lane_wps, traj_arr, refPath, s_vec, kappa_vec, theta_vec, vx_vec] = ...
    reference_path(world, spawn, s);

%% =========================================================
%  3. CONTROLLER SETUP (PLANNER + TRACKER)
%% =========================================================
[Ad_planner, Bd_planner, planner] = planner_setup(s);
[Ad, Bd, Cd, tracker, xo, uo] = tracking_setup(s);

%% =========================================================
%  4. RLS ESTIMATOR
%% =========================================================
rls = RLS([s.C_f; s.C_r], s.RLS_P_INIT, s.RLS_LAMBDA);
fprintf('RLS estimator initialized (lambda=%.3f, P0=%.1e)\n', ...
    s.RLS_LAMBDA, s.RLS_P_INIT);

%% =========================================================
%  5. TRAFFIC
%% =========================================================
tm_mod = py.importlib.import_module('traffic_manager');
traffic = tm_mod.TrafficManagerController(client, world, s.TM_PORT);
traffic.create_dense_traffic(py.list(lane_wps), true);
cleanup_traffic = onCleanup(@() cleanup_traffic_fn(traffic));

% Trajectory predictor (needs the Trajectron++ server)
predictor = [];
if s.USE_PREDICTOR
    predictor_mod = py.importlib.import_module('trajectory_predictor');
    predictor = predictor_mod.TrajectoryPredictor(world, vehicle, ...
        s.PREDICTOR_PORT, s.PREDICTOR_MODEL, s.PREDICTOR_SAMPLES, ...
        s.PREDICTOR_BOUND, s.PREDICTOR_COVERAGE, s.PREDICTOR_RISK, s.DT_PLANNER, int32(s.N_planner));
end

% Set initial velocity to target speed (global frame, matches python_port)
vehicle.set_target_velocity(py.carla.Vector3D(pyargs( ...
    'x', s.VX_REF, 'y', 0.0, 'z', 0.0)));

%% =========================================================
%  6. FIND SPAWN OFFSET
%% =========================================================
% Tick once to read ego.s and compute s_spawn
world.tick();
ego_init = get_ego_state_init(vehicle, refPath, s.PLANNER_WARMUP_STEPS, s.POSITION_OFFSET_WARMUP);
s_spawn = ego_init.s;
fprintf('Spawn arc-length offset: %.3f m\n', s_spawn);

%% =========================================================
%  7. SIMULATION LOOP
%% =========================================================
runner(world, vehicle, spectator, s, refPath, s_vec, kappa_vec, ...
    theta_vec, vx_vec, lane_wps, traffic, predictor, planner, Ad_planner, Bd_planner, ...
    tracker, Ad, Bd, xo, uo, rls, s_spawn, traj_arr);

%% =========================================================
%  8. TEARDOWN (handled by onCleanup objects)
%% =========================================================
fprintf('Simulation complete. Cleanup handled by onCleanup objects.\n');

%% =========================================================
%  HELPER FUNCTIONS
%% =========================================================

function ego = get_ego_state_init(vehicle, refPath, settle_steps, settle_offset)
% Read initial ego state for s_spawn computation.
    ego.valid = false;
    tf    = vehicle.get_transform();
    vel   = vehicle.get_velocity();
    accel = vehicle.get_acceleration();
    ang   = vehicle.get_angular_velocity();

    psi = deg2rad(double(tf.rotation.yaw));
    x   = double(tf.location.x);
    y   = double(tf.location.y);

    if 1 < settle_steps
        x = x + settle_offset;
    end

    vx =  double(vel.x)*cos(psi) + double(vel.y)*sin(psi);
    ax =  double(accel.x)*cos(psi) + double(accel.y)*sin(psi);
    wz = deg2rad(double(ang.z));

    kappa_glob = 0.0;
    if abs(vx) > 0.5
        kappa_glob = wz / vx;
    end

    try
        frenet = global2frenet(refPath, [x, y, psi, kappa_glob, vx, ax]);
    catch
        s_val = 0.0;
        return;
    end

    ego.valid = true;
    ego.s     = frenet(1);
    ego.x     = x;
    ego.y     = y;
    ego.vx    = vx;
end

function restore_carla_settings(world, original_settings)
% Restore CARLA world settings (async mode off).
    try
        original_settings.synchronous_mode = false;
        world.apply_settings(original_settings);
    catch
        % Ignore errors during cleanup
    end
end

function cleanup_traffic_fn(traffic)
% Destroy all traffic agents and shut down TM.
    try
        traffic.destroy_all_agents(false);
    catch
        % Ignore errors during cleanup
    end
    try
        traffic.shut_down();
    catch
        % Ignore errors during cleanup
    end
end

function destroy_actor(actor)
% Destroy a CARLA actor (ego vehicle).
    try
        actor.destroy();
    catch
        % Ignore errors during cleanup
    end
end