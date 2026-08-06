function [planner, Uk, x_pred, sol] = solve_dense_mpc(planner, yref, Xk)
%SOLVE_DENSE_MPC Run one dense MPC planner step using CasADi and update planner memory.

% Ensure inputs are plain doubles (guard against CasADi DM leaking in)
Xk   = double(Xk(:));
yref = double(yref);

q = size(planner.Cd1, 1);
if isequal(size(yref), [q, 1])
    yref = repmat(yref, 1, planner.N);
elseif isequal(size(yref), [q, planner.N])
    % already horizon-shaped
elseif isequal(numel(yref), q * planner.N)
    yref = reshape(yref, q, planner.N);
else
    error('solve_dense_mpc: invalid yref size [%s].', mat2str(size(yref)));
end

n_obs = numel(planner.obs);

if n_obs > 0
    r_o_x = zeros(n_obs, planner.N);
    r_o_y = zeros(n_obs, planner.N);
    L_o   = zeros(n_obs, 1);
    W_o   = zeros(n_obs, 1);
    for i = 1:n_obs
        r_o_x(i, :) = planner.obs(i).P_x(1:planner.N)';
        r_o_y(i, :) = planner.obs(i).P_y(1:planner.N)';
        L_o(i)      = planner.obs(i).L;
        W_o(i)      = planner.obs(i).W;
    end
    obs_params = [reshape(r_o_x, planner.N * n_obs, 1);
                  reshape(r_o_y, planner.N * n_obs, 1);
                  L_o;
                  W_o];

    n_active = sum((L_o > eps) | (W_o > eps));

    try
        result = planner.mpc_func(Xk, yref, obs_params);
    catch ME
        fprintf('\n--- MPC SOLVER ERROR ---\n');
        fprintf('Error ID:  %s\n', ME.identifier);
        fprintf('Error msg: %s\n', ME.message);
        fprintf('Active obstacles: %d / %d\n', n_active, n_obs);
        fprintf('State Xk:    [%s]\n', num2str(Xk'));
        fprintf('Reference:   [%s]\n', num2str(yref'));
        rethrow(ME);
    end
else
    try
        result = planner.mpc_func(Xk, yref);
    catch ME
        fprintf('\n--- MPC SOLVER ERROR (no obs) ---\n');
        fprintf('Error ID:  %s\n', ME.identifier);
        fprintf('Error msg: %s\n', ME.message);
        rethrow(ME);
    end
end

% ---- Extract and convert outputs to plain double ----
U_sol = full(result{1});     % [nu x N]
X_sol = full(result{2});     % [nx x N]
b_sol = result{3};           % binary vars (may be empty)

% Package raw solver outputs for diagnostics
sol = struct('U', U_sol, 'X', X_sol, 'b', b_sol);

% First control action
Uk = U_sol(:, 1);            % [nu x 1], plain double

% Predicted states (all N steps; caller can trim as needed)
x_pred = X_sol;              % [nx x N], plain double

% Update planner memory with plain-double arithmetic
Xk1            = planner.Ad1 * Xk + planner.Bd1 * Uk;
planner.last_DXk = Xk1 - Xk;

end