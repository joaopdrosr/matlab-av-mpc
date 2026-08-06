function planner = build_dense_mpc(A, B, C, N, m, Q, R, lbu, ubu, n_obs, obs, C_1)
%BUILD_DENSE_MPC Build a function-based dense MPC planner state struct using CasADi.
%
% This replaces the PathPlanningMPC class with a plain MATLAB struct that
% stores the CasADi MPC function plus the planner memory needed between
% solves (last control and last state increment).

if nargin < 10 || isempty(n_obs)
    n_obs = 0;
end

if nargin < 11 || isempty(obs)
    obs = repmat(default_obstacle_template(N), max(n_obs, 1), 1);
end

if nargin < 12 || isempty(C_1)
    C_1 = 0.5;
end

assert(~isempty(A) && ~isempty(B) && ~isempty(C), ...
    'build_dense_mpc: A, B and C must be provided.');

if n_obs <= 0
    n_obs = numel(obs);
end
if n_obs <= 0
    n_obs = 1;
end

% Build CasADi MPC function
mpc_func = build_casadi_mpc(A, B, C, N, m, Q, R, lbu, ubu, n_obs);

nu = size(B, 2);
nx = size(A, 1);
ny = size(C, 1);

planner = struct( ...
    'N', N, ...
    'M', m, ...
    'Ad1', A, ...
    'Bd1', B, ...
    'Cd1', C, ...
    'Dd1', zeros(ny, nu), ...
    'Q_miqp', Q(:), ...
    'R_miqp', R(:), ...
    'Umin', repmat(lbu(:), m, 1), ...
    'Umax', repmat(ubu(:), m, 1), ...
    'C_1', C_1, ...
    'obs', obs(:), ...
    'mpc_func', mpc_func, ...
    'last_Uk', zeros(nu, 1), ...
    'last_DXk', zeros(nx, 1));
end

function obs = default_obstacle_template(N)
obs = struct( ...
    'L', 0.0, ...
    'W', 0.0, ...
    'V_x', 0.0, ...
    'P_x', -20 * ones(N, 1), ...
    'P_y', -10 * ones(N, 1));
end

function prob = build_casadi_mpc(A, B, C, N, m, Q, R, lbu, ubu, n_obs)
    % Initialize CasADi
    addpath('casadi');
    run('casadi/SwigRef.m');
    
    [nx, nu] = size(B);  
    [ny, ~] = size(C);
    
    % Create an Opti instance
    opti = casadi.Opti('conic');

    % MPC Optimization Variables
    X = casadi.MX(nx, N); % State trajectory over prediction horizon (without initial state)
    U = opti.variable(nu, N);    % Control inputs over prediction horizon

    if n_obs > 0
        b = opti.variable(4*n_obs, N);
    else
        b = [];
    end

    % MPC Parameters
    x_init = opti.parameter(nx, 1);  
    ref = opti.parameter(ny, N);
   
    if n_obs > 0
        r_o_x = opti.parameter(n_obs, N);
        r_o_y = opti.parameter(n_obs, N);
        L_o = opti.parameter(n_obs, 1);    
        W_o = opti.parameter(n_obs, 1);
    end
    
    X_k = x_init;

    % Initialize cost
    cost = 0;
    
    % Big-M value for obstacle avoidance constraints.
    % Must be large enough to accommodate obstacle positions (1e6) and state bounds.
    % Typical values: 1e5 - 1e7. Using 1e6 ensures numerical stability with P_x = 1e6.
    M = 1e6;

    for k = 1:N
        if k <= m
            X_k = A * X_k + B * U(:, k);
        else
            X_k = A * X_k + B * U(:, m);
        end

        % State error
        Y_k = C * X_k;
        state_error = Y_k - ref(:, k);

        % Control error
        if k < m  
            control_error = U(:, k+1) - U(:, k);
        else
            control_error = zeros(nu, 1);
        end

        % Add state and control cost to the total cost
        cost = cost + state_error' * diag(Q) * state_error + control_error' * diag(R) * control_error;
        
        X(:, k) = X_k;

        if n_obs > 0
            v = X_k(2);

            for i = 1:n_obs
                % Add big-M obstacle avoidance constraints for all obstacle slots.
                % Disabled obstacles (L=0, W=0) become non-restrictive and don't interfere.
                opti.subject_to(X_k(1) <= r_o_x(i,k) - (L_o(i) + v * 0.5) + M * b(1+4*(i-1), k));
                opti.subject_to(X_k(1) >= r_o_x(i,k) + (L_o(i) + v * 0.5) - M * b(2+4*(i-1), k));
                opti.subject_to(X_k(3) <= r_o_y(i,k) - W_o(i) + M * b(3+4*(i-1), k));  
                opti.subject_to(X_k(3) >= r_o_y(i,k) + W_o(i) - M * b(4+4*(i-1), k));
                opti.subject_to(sum(b(:, k)) <= 3);
            end
        end
    end    

    opti.subject_to(lbu(1) <= U(1, :) <= ubu(1));
    opti.subject_to(lbu(2) <= U(2, :) <= ubu(2)); 

    if n_obs > 0
        opti.subject_to(0 <= b <= 1);
    end

    % Set the cost to be minimized
    opti.minimize(cost);

    % Solver options
    if n_obs > 0
        % Use CPLEX for mixed-integer obstacle avoidance problems.
        % The binary variables b(:,k) control the big-M constraints.
        opts.expand = 1;
        opts.print_time = 0;
        opts.error_on_fail = false;  % Allow solver to return even if infeasible
        opti.solver('cplex', opts);
        
        obs_params = vertcat(reshape(r_o_x, N*n_obs, 1), reshape(r_o_y, N*n_obs, 1), L_o, W_o);
        params = {x_init, ref, obs_params};
    else
        opts.expand = 1;
        opts.print_time = 0;
        opts.error_on_fail = false;
        opti.solver('qpoases', opts);
        
        params = {x_init, ref};
    end

    vars = {U, X, b};
    prob = opti.to_function('mpc_casadi', params, vars);
end
