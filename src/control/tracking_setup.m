function [Ad, Bd, Cd, tracker, xo, uo] = tracking_setup(s)
%TRACKING_SETUP  Configure the trajectory tracking MPC.
%
%   Mirrors python_port/src/control/tracking_setup.py and the tracker
%   setup section of simulation_carla_frenet_matlab.m.
%
%   Uses the existing MATLAB TrajectoryTrackingMPC class directly -- no
%   Python wrapper (matlab_wrappers.py) is needed in the MATLAB core.
%
%   The controllers/trajectory_tracking/ and vehicle_models/ folders must
%   be on the MATLAB path (main.m adds them).
%
%   Inputs:
%       s - settings struct (from config/settings.m)
%
%   Outputs:
%       Ad     - discrete state matrix (5 x 6)
%       Bd     - discrete input matrix (5 x 2)
%       Cd     - output matrix (5 x 6)
%       tracker - TrajectoryTrackingMPC object
%       xo     - equilibrium state (6 x 1)
%       uo     - equilibrium input (2 x 1)

    % --- Equilibrium state and input ---
    xo = [s.VX_REF; 0; 0; 0; 0; 0];
    uo = [0; 0];

    % --- Linearize bicycle model at equilibrium ---
    params = [s.C_f; s.C_r; 0.0];
    [Ac, Bc] = lin_dynamic_bicycle_frenet(xo, uo, params);

    % --- Output matrix: select [vx, wz, ye, epsi, s] (drop vy) ---
    Cc = diag([1, 0, 1, 1, 1, 1]);
    Cc = Cc(any(Cc, 2), :);
    Dc = zeros(size(Cc, 1), 2);

    % --- Discretize (zero-order hold) ---
    sys = c2d(ss(Ac, Bc, Cc, Dc), s.DT_MPC, 'zoh');
    Ad = sys.A;
    Bd = sys.B;
    Cd = sys.C;
    Dd = sys.D;

    % --- Create tracker object ---
    switch s.TRACKER_TYPE
        case 'cplex'
            tracker = TrajectoryTrackingMPC(Ac, Bc, Ad, Bd, Cd, Dd, ...
                s.mpc_horizon, s.mpc_control, ...
                s.Q_diag, s.R_diag, ...
                s.lbu, s.ubu);
        case 'yalmip'
            tracker = YALMIP_Tracker(Ac, Bc, Ad, Bd, Cd, Dd, ...
                s.mpc_horizon, s.mpc_control, ...
                s.Q_diag, s.R_diag, ...
                s.lbu, s.ubu, s.TRACKER_SOLVER);
        otherwise
            error('Unknown TRACKER_TYPE: %s', s.TRACKER_TYPE);
    end

    fprintf('Tracking MPC configured: N=%d, M=%d, dt=%.3f s\n', ...
        s.mpc_horizon, s.mpc_control, s.DT_MPC);
end