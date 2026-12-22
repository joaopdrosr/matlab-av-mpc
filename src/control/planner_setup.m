function [Ad_planner, Bd_planner, planner] = planner_setup(s)
%PLANNER_SETUP  Configure the path planning MIQP MPC.
%
%   Mirrors python_port/src/control/planner_setup.py and the planner
%   setup section of simulation_carla_frenet_matlab.m.
%
%   Uses the existing MATLAB PathPlanningMPC class directly -- no Python
%   wrapper (matlab_wrappers.py) is needed in the MATLAB core.
%
%   The controllers/path_planning/ folder must be on the MATLAB path
%   (main.m adds it).
%
%   Inputs:
%       s - settings struct (from config/settings.m)
%
%   Outputs:
%       Ad_planner - discrete state matrix (4 x 4)
%       Bd_planner - discrete input matrix (4 x 2)
%       planner   - PathPlanningMPC object

    % --- Double-integrator model: [s, vx, ye, vy] ---
    A_planner = [0, 1, 0, 0;
                 0, 0, 0, 0;
                 0, 0, 0, 1;
                 0, 0, 0, 0];

    B_planner = [0, 0;
                 1, 0;
                 0, 0;
                 0, 1];

    C_planner = eye(4);
    D_planner = zeros(4, 2);

    % --- Discretize (zero-order hold) ---
    sys_d = c2d(ss(A_planner, B_planner, C_planner, D_planner), s.DT_PLANNER, 'zoh');
    Ad_planner = sys_d.A;
    Bd_planner = sys_d.B;
    Cd_planner = sys_d.C;
    Dd_planner = sys_d.D;

    % --- Initialize obstacle struct array ---
    %   All slots disabled (far away, zero size) initially.
    obs_init = repmat(struct('L', 0, 'W', 0, 'V_x', 0, ...
        'P_x', -10 * ones(s.N_planner, 1), ...
        'P_y', zeros(s.N_planner, 1)), s.OBSTACLE_SLOTS, 1);

    % --- Create planner object ---
    switch s.PLANNER_TYPE
        case 'cplex'
            planner = PathPlanningMPC(obs_init, 0.5, Ad_planner, Bd_planner, ...
                Cd_planner, Dd_planner, s.N_planner, s.M_planner, ...
                [1; 1; 1; 1], [20; 20]);
        case 'yalmip'
            planner = YALMIP_MPC(obs_init, 0.5, Ad_planner, Bd_planner, ...
                Cd_planner, Dd_planner, s.N_planner, s.M_planner, ...
                [1; 1; 1; 1], [20; 20], s.PLANNER_SOLVER);
        otherwise
            error('Unknown PLANNER_TYPE: %s', s.PLANNER_TYPE);
    end

    fprintf('Path planner configured: N=%d, M=%d, dt=%.3f s\n', ...
        s.N_planner, s.M_planner, s.DT_PLANNER);
end