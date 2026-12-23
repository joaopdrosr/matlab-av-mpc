function s = settings()
%SETTINGS  Central configuration for the MATLAB core pipeline.
%          Mirrors python_port/config/settings.py so that the MATLAB core
%          runs the simulation with the same parameters as the Python port.
%
%          MATLAB is the main driver; Python (CARLA, traffic) is called
%          from MATLAB via the Python engine (py.* / py.importlib).
%
%          Usage:
%             s = settings;
%             s.VX_REF  -> 90/3.6

s = struct();

% --- CARLA connection (machine-specific; mirror .env defaults) ---
s.CARLA_HOST          = 'localhost';
s.CARLA_PORT          = int32(2000);
s.TM_PORT             = int32(8000);
s.CARLA_TIMEOUT       = 60.0;
s.CARLA_MAP           = 'Town04';
s.FIXED_DELTA_SECONDS = 0.01;

% --- Ego vehicle scenario ---
s.VEHICLE_BLUEPRINT   = 'vehicle.tesla.model3';
s.SPAWN_POINT_INDEX   = int32(2);       % 1-based to match MATLAB indexing
s.MAX_BRAKE_TORQUE    = 2000.0;         % matches python_port settings.py
s.SPECTATOR_HEIGHT    = 30.0;

% --- Simulation parameters ---
s.DIST_STEP           = 2.0;
s.TOTAL_LENGTH        = 3010.0;
s.VX_REF              = 90/3.6;
s.MAX_SIM_STEPS       = 20000;
s.GOAL_TOLERANCE      = 100.0;

% --- Obstacle detection ---
s.MAX_OBSTACLES              = 4;
s.OBSTACLE_LOOKAHEAD         = 120.0;
s.OBSTACLE_LATERAL_RANGE     = 12.0;
% EGO RESPONSIBILITY POLICY:
%   1. The ego vehicle is responsible to avoid collisions with vehicles that
%      are AHEAD and in the NEAR LANES (ego lane + adjacent lanes).
%   2. Vehicles BEHIND in the SAME lane are responsible to avoid the ego, so
%      they are never treated as obstacles.
% OBSTACLE_NEAR_LANE_RANGE: lateral offset (m) that defines the "near lanes";
%   covers the ego's lane plus one adjacent lane on each side (~1.5 lane widths).
s.OBSTACLE_NEAR_LANE_RANGE   = 5.5;
s.OBSTACLE_MIN_DIST          = 2.0;     % min distance ahead (matches sim script)
s.OBSTACLE_GHOST_LOOKAHEAD   = 1000.0; % s of the ghost (absent) obstacle
s.OBSTACLE_BASE_LENGTH       = 5.0;
s.OBSTACLE_WIDTH             = 2.5;     % matches python_port settings.py

% --- Trajectory prediction (Trajectron++) ---
% true  -> each car is one box that grows to cover its predicted futures;
%          needs the Trajectron++ server running (see README)
% false -> each car keeps its lane offset and its current acceleration
s.USE_PREDICTOR      = true;
s.PREDICTOR_PORT     = int32(4747);
s.PREDICTOR_MODEL    = 'lyft_mm_base_tpp-11_Sep_2022_18_56_49';
s.PREDICTOR_SAMPLES  = 1000;            % sampled futures per car
s.PREDICTOR_BOUND    = 'samples';       % 'samples', 'gaussian' or 'cvar'
s.PREDICTOR_COVERAGE = 1.0;             % 'samples': share of them inside the box (1 = all)
s.PREDICTOR_RISK     = 0.05;            % 'gaussian', 'cvar': risk per side, car and step

% --- Initialization / warmup ---
s.PLANNER_WARMUP_STEPS = 5;
s.MPC_WARMUP_STEPS     = 10;
s.POSITION_OFFSET_WARMUP = 0.5;
s.FLUSH_TICKS          = 5;

% --- Reference resampling ---
s.RESAMPLE_WINDOW = 500;

% --- Vehicle dynamics ---
s.VEHICLE_MASS   = 1845.0;
s.VEHICLE_IZ     = 2747.0;
s.LF             = 1.168;
s.LR             = 1.836;
s.ACCEL_MAX_NORM = 5.0;      % m/s^2 at full throttle
s.BRAKE_MAX_NORM = 10.0;     % m/s^2 at full brake

% --- Lateral acceleration filter (RLS) ---
s.AY_CLAMP_MAX  = 20.0;
s.AY_CLAMP_MIN  = -20.0;
s.AY_FILTER_NEW = 0.2;
s.AY_FILTER_OLD = 0.8;
s.AY_CLIP_MAX   = 5.0;
s.AY_CLIP_MIN   = -5.0;

% --- RLS estimation ---
s.RLS_CF_MIN         = 1000.0;
s.RLS_CF_MAX         = 300000.0;
s.RLS_CR_MIN         = 1000.0;
s.RLS_CR_MAX         = 300000.0;
s.RLS_COV_THRESHOLD  = 0.5;
s.RLS_LAMBDA         = 0.99;
s.RLS_P_INIT         = 1e5;
s.C_f                = 63000.0;
s.C_r                = 36000.0;

% --- Planner / MPC timing ---
s.DT_PLANNER     = 0.2;
s.DT_MPC         = 0.02;     % must be a multiple of FIXED_DELTA_SECONDS
s.N_planner      = 10;
s.M_planner      = 5;
s.mpc_horizon    = 40;
s.mpc_control    = 5;
s.MODEL_SPEED_STEP = 0.5;    % m/s, update the tracking model when the speed changes this much
s.MODEL_MIN_SPEED  = 3.0;    % m/s, lowest speed of the tracking model

% planner_steps / mpc_steps are derived (number of CARLA ticks):
s.planner_steps  = round(s.DT_PLANNER / s.FIXED_DELTA_SECONDS);
s.mpc_steps      = round(s.DT_MPC     / s.FIXED_DELTA_SECONDS);

% --- MPC weights ---
s.Q_diag = [1.0; 0.0; 1.0; 0.0; 1.0];
s.R_diag = [20.0; 20.0];

% --- Control limits ---
s.lbu = [-10.0; -deg2rad(5)];
s.ubu = [ 5.0;  deg2rad(5)];

% --- Controller implementations ---
% 'cplex'  -> existing PathPlanningMPC / TrajectoryTrackingMPC
% 'yalmip' -> YALMIP_MPC / YALMIP_Tracker
s.PLANNER_TYPE = 'cplex';
s.TRACKER_TYPE = 'cplex';

% --- YALMIP solver selection ---
s.PLANNER_SOLVER = 'cplex';     % default for planner (MIQP)
s.TRACKER_SOLVER = 'quadprog';  % default for tracker (QP)

% --- Paths ---
s.DATA_DIR = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data');

end