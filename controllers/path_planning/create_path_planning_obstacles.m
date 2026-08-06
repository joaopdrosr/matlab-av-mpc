function obs = create_path_planning_obstacles(L, W, Vx, Px, Py, N, max_obs)
    %CREATE_PATH_PLANNING_OBSTACLES Build a MATLAB struct array for PathPlanningMPC.
    %   L, W, Vx are column vectors of length max_obs.
    %   Px and Py are N-by-max_obs matrices.

    obs = repmat(struct('L', 0, 'W', 0, 'V_x', 0, ...
                       'P_x', -10 * ones(N, 1), 'P_y', zeros(N, 1)), ...
                  max_obs, 1);

    L = double(L(:)); W = double(W(:)); Vx = double(Vx(:));
    Px = double(Px); Py = double(Py);

    for i = 1:min(max_obs, numel(L))
        obs(i).L   = L(i);
        obs(i).W   = W(i);
        obs(i).V_x = Vx(i);
        obs(i).P_x = Px(:, i);
        obs(i).P_y = Py(:, i);
    end
end
