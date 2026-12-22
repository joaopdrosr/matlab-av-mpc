function runner(world, vehicle, spectator, s, refPath, s_vec, kappa_vec, ...
    theta_vec, vx_vec, lane_wps, traffic, predictor, planner, Ad_planner, Bd_planner, ...
    tracker, Ad, Bd, xo, uo, rls, s_spawn, traj_arr)
%RUNNER  Main simulation loop.
%
%   Mirrors python_port/src/simulation/runner.py (run_simulation_loop).
%
%   MATLAB is the main driver.  At each CARLA tick:
%     - Update spectator
%     - Every planner_steps ticks: run planner step (MIQP + resample)
%     - Every mpc_steps ticks: run MPC step (state estimation + RLS + QP)
%     - Every tick: apply control to the ego vehicle
%
%   Inputs:
%       world       - py.carla.World handle
%       vehicle     - py.carla.Actor (ego vehicle)
%       spectator   - py.carla.Actor (spectator)
%       s           - settings struct
%       refPath     - MATLAB referencePathFrenet object
%       s_vec       - arc-length samples
%       kappa_vec   - curvature samples
%       theta_vec   - heading samples
%       vx_vec      - velocity profile samples
%       lane_wps    - cell array of waypoints (for traffic)
%       traffic     - py traffic_manager.TrafficManagerController handle
%       predictor   - py trajectory_predictor.TrajectoryPredictor, or [] for none
%       planner     - PathPlanningMPC object
%       Ad_planner  - planner discrete state matrix
%       Bd_planner  - planner discrete input matrix
%       tracker     - TrajectoryTrackingMPC object
%       Ad, Bd      - tracker discrete matrices
%       xo, uo      - equilibrium state/input
%       rls         - RLS estimator object
%       s_spawn     - arc-length offset at spawn
%       traj_arr    - reference trajectory array

    % --- Initialize logs ---
    logs = logging_utils('init');

    % --- Initialize loop state variables ---
    u_applied = [0.0; 0.0];
    sim_time = 0.0;
    ay_measured = 0.0;
    x0 = [s.VX_REF; 0; 0; 0; 0; 0];
    x_predicted = x0;

    planner_state = [0; s.VX_REF; 0; 0];
    planner_state_prev = planner_state;
    resampled_ref = [];
    i_ref = 1;
    s_ref = 0.0;

    accel_cmd = 0.0;
    steer_cmd = 0.0;

    k = 0;
    done = false;

    planner_period = s.planner_steps;
    tracker_period = s.mpc_steps;

    fprintf('Starting MATLAB core simulation loop...\n');
    fprintf('  Planner: every %d ticks (dt=%.3f s)\n', planner_period, s.DT_PLANNER);
    fprintf('  Tracker: every %d ticks (dt=%.3f s)\n', tracker_period, s.DT_MPC);

    for k = 1:s.MAX_SIM_STEPS

        world.tick();
        update_spectator(spectator, vehicle, s.SPECTATOR_HEIGHT);

        % -----------------------------------------------------------------
        %  PATH PLANNER  (every planner_period steps; 0-based like Python)
        % -----------------------------------------------------------------
        if mod(k-1, planner_period) == 0
            try
                ego = get_ego_state(vehicle, refPath, k, s.PLANNER_WARMUP_STEPS, s.POSITION_OFFSET_WARMUP);
                if ~ego.valid; continue; end

                % Advance s_ref in planner frame
                s_ref = s_ref + s.VX_REF * s.DT_PLANNER;

                % Build planner reference (planner frame, lane centre)
                y_ref_plan = zeros(4, s.N_planner);
                for ii = 1:s.N_planner
                    y_ref_plan(:, ii) = [s_ref + s.VX_REF * (ii-1) * s.DT_PLANNER;
                                         s.VX_REF;
                                         0;
                                         0];
                end

                % Update obstacle slots.
                % Responsibility policy:
                %   1. Ego avoids vehicles AHEAD in the NEAR LANES (ego lane
                %      + adjacent lanes, defined by OBSTACLE_NEAR_LANE_RANGE).
                %   2. Vehicles BEHIND in the same lane are responsible to
                %      avoid the ego, so they are never added as obstacles.
                planner.obs = get_obstacles(traffic, predictor, ego, refPath, s.N_planner, ...
                    s.DT_PLANNER, s.MAX_OBSTACLES, s.OBSTACLE_SLOTS, s.OBSTACLE_MIN_DIST, ...
                    s.OBSTACLE_LOOKAHEAD, s.OBSTACLE_NEAR_LANE_RANGE, ...
                    s.OBSTACLE_BASE_LENGTH, s.OBSTACLE_WIDTH, ...
                    s.OBSTACLE_LENGTH_SPEED_SCALE, s_spawn, ego.vx);

                % Debug output
                fprintf('\n[DEBUG] Time: %.2f s\n', sim_time);
                fprintf('EGO (Real)     : s = %.2f, vx = %.2f\n', ego.s - s_spawn, ego.vx);
                fprintf('EGO (Planner)  : s = %.2f, vx = %.2f\n', planner_state(1), planner_state(2));

                has_obs = false;
                for dbg_i = 1:s.OBSTACLE_SLOTS
                    if planner.obs(dbg_i).P_x(1) > -5
                        has_obs = true;
                        obs_dist = planner.obs(dbg_i).P_x(1) - (ego.s - s_spawn);
                        fprintf('OBS %d          : P_x = %.2f, P_y = %.2f, V_x = %.2f (Dist to Ego: %.2f m, prob %.0f%%)\n', ...
                            dbg_i, planner.obs(dbg_i).P_x(1), planner.obs(dbg_i).P_y(1), ...
                            planner.obs(dbg_i).V_x, obs_dist, 100 * planner.obs(dbg_i).prob);
                    end
                end
                if ~has_obs
                    fprintf('OBS            : None detected in range.\n');
                end

                % Solve MIQP
                t_start = tic;
                [Uk_plan, ~, ~] = planner.solve(y_ref_plan, planner_state);
                logs.planner_sol_time(end+1) = toc(t_start);

                % Advance planner state
                planner_state_prev = planner_state;
                planner_state = planner.Ad1 * planner_state + planner.Bd1 * Uk_plan;

                % Interpolate planner output to MPC resolution
                yref_k = [planner_state_prev, planner_state];  % 4x2
                rows = yref_k([1, 3, 2], :);                    % [s; ye; vx]
                psi_ref = tan(yref_k(4, :) ./ max(yref_k(2, :), 1e-3));

                t_orig = [0, s.DT_PLANNER];
                t_new = 0:s.DT_MPC:(s.RESAMPLE_WINDOW * s.DT_MPC - s.DT_MPC);
                resampled_ref = [interp1(t_orig, rows(1,:), t_new, 'spline', 'extrap');
                                 interp1(t_orig, rows(2,:), t_new, 'spline', 'extrap');
                                 interp1(t_orig, rows(3,:), t_new, 'spline', 'extrap');
                                 interp1(t_orig, psi_ref,   t_new, 'spline', 'extrap')];
                i_ref = 1;

                % --- Debug log (matches python_port debug_log) ---
                dbg_entry.time = sim_time;
                dbg_entry.s_ego = ego.s - s_spawn;
                dbg_entry.vx_ego = ego.vx;
                dbg_entry.s_planner = planner_state(1);
                dbg_entry.vx_planner = planner_state(2);
                logs.debug_log(end+1) = dbg_entry;

                % --- Obstacle log (matches python_port obstacle_log) ---
                obs_cells = {};
                for oi = 1:min(numel(planner.obs), s.MAX_OBSTACLES)
                    if planner.obs(oi).P_x(1) > -5
                        obs_entry.s = planner.obs(oi).P_x(1) + s_spawn;
                        obs_entry.ye = planner.obs(oi).P_y(1);
                        obs_entry.dist = planner.obs(oi).P_x(1) - (ego.s - s_spawn);
                        obs_cells{end+1} = obs_entry;
                    end
                end
                obs_log_entry.time = sim_time;
                obs_log_entry.s_ego = ego.s;
                obs_log_entry.num_obstacles = numel(obs_cells);
                obs_log_entry.obstacles = obs_cells;
                logs.obstacle_log{end+1} = obs_log_entry;

            catch ME
                warning('Planner failed at t=%.2f s: %s. Holding previous reference.', ...
                    sim_time, ME.message);
            end
        end

        % -----------------------------------------------------------------
        %  TRACKING MPC  (every tracker_period steps; 0-based like Python)
        % -----------------------------------------------------------------
        if mod(k-1, tracker_period) == 0
            try
                ego = get_ego_state(vehicle, refPath, k, s.MPC_WARMUP_STEPS, s.POSITION_OFFSET_WARMUP);
                if ~ego.valid; continue; end

                % Build tracker reference over the horizon
                if ~isempty(resampled_ref) && i_ref + s.mpc_horizon - 1 <= size(resampled_ref, 2)
                    idx = i_ref:i_ref + s.mpc_horizon - 1;
                    s_abs = resampled_ref(1, idx) + s_spawn;
                    ye_ref = resampled_ref(2, idx);
                    vx_ref = resampled_ref(3, idx);
                    epsi_ref = wrap_to_pi(resampled_ref(4, idx) - ego.yaw_road);
                else
                    s_abs = ego.s + s.VX_REF * s.DT_MPC * (0:s.mpc_horizon-1);
                    vx_ref = s.VX_REF * ones(1, s.mpc_horizon);
                    ye_ref = zeros(1, s.mpc_horizon);
                    epsi_ref = zeros(1, s.mpc_horizon);
                end

                Y_ref = zeros(s.mpc_horizon, 5);
                for ii = 1:s.mpc_horizon
                    kappa = interp1(s_vec, kappa_vec, s_abs(ii), 'spline', 'extrap');
                    v = vx_ref(ii);
                    Y_ref(ii, :) = [v, v*kappa, ye_ref(ii), epsi_ref(ii), s_abs(ii)];
                end

                % Current state
                x_k = [ego.vx; ego.vy; ego.wz; ego.ye; ego.epsi; ego.s];
                x0 = x_k;
                x_predicted = Ad * x_k + Bd * u_applied;

                % --- RLS parameter update ---
                if size(logs.states, 1) >= 2
                    states_mat = logs.states;
                    dot_vy = (states_mat(end, 2) - states_mat(end-1, 2)) / s.DT_MPC;
                    ay_raw = dot_vy + states_mat(end, 1) * states_mat(end, 3);
                    ay_clamped = max(min(ay_raw, s.AY_CLAMP_MAX), s.AY_CLAMP_MIN);
                    ay_measured = s.AY_FILTER_NEW * ay_clamped + s.AY_FILTER_OLD * ay_measured;
                    logs.log_ay(end+1) = ay_measured;
                    ay_measured = max(min(ay_measured, s.AY_CLIP_MAX), s.AY_CLIP_MIN);

                    inputs_mat = logs.inputs;
                    term_f = inputs_mat(end, 1) - (states_mat(end, 1) + s.LF * states_mat(end, 3)) / states_mat(end, 1);
                    term_r = (-states_mat(end, 2) + s.LR * states_mat(end, 3)) / states_mat(end, 1);

                    phi = [term_f; term_r];
                    y_RLS = s.VEHICLE_MASS * ay_measured;

                    theta_est = rls.step(phi, y_RLS);
                    Cf_est = max(min(theta_est(1), s.RLS_CF_MAX), s.RLS_CF_MIN);
                    Cr_est = max(min(theta_est(2), s.RLS_CR_MAX), s.RLS_CR_MIN);

                    if sqrt(trace(rls.P)^2) < s.RLS_COV_THRESHOLD
                        logs.param_history(end+1, :) = [Cf_est, Cr_est];
                        logs.cov_history{end+1} = rls.P;
                    end
                end

                % --- Solve tracking MPC ---
                t_start = tic;
                [u_track, ~] = tracker.solve(Y_ref(1,:)', x_k);
                logs.sol_time(end+1) = toc(t_start);

                accel_cmd = u_track(1);
                steer_cmd = u_track(2);
                u_applied = [accel_cmd; steer_cmd];
                i_ref = i_ref + 1;

                % --- Log state ---
                logs.log_time(end+1) = sim_time;
                logs.log_vx(end+1) = ego.vx;
                logs.log_vx_ref(end+1) = vx_ref(1);
                logs.log_ye(end+1) = ego.ye;
                logs.log_epsi(end+1) = ego.epsi;
                logs.traj_veh_x(end+1) = ego.x;
                logs.traj_veh_y(end+1) = ego.y;
                logs.states(end+1, :) = x_k';
                logs.inputs(end+1, :) = u_applied';
                logs.tracking_ref(end+1, :) = Y_ref(1, :);

                % --- Goal check (matches python_port) ---
                if sqrt((ego.s - s.TOTAL_LENGTH)^2) < s.GOAL_TOLERANCE
                    fprintf('Route end reached.\n');
                    done = true;
                end
            catch ME
                warning('Tracker failed at t=%.2f s: %s.', sim_time, ME.message);
            end
        end

        % -----------------------------------------------------------------
        %  APPLY CONTROL  (every tick)
        % -----------------------------------------------------------------
        ctrl = py.carla.VehicleControl();
        if accel_cmd > 0
            ctrl.throttle = min(accel_cmd / s.ACCEL_MAX_NORM, 1.0);
            ctrl.brake = 0.0;
        else
            ctrl.throttle = 0.0;
            ctrl.brake = min(-accel_cmd / s.ACCEL_MAX_NORM, 1.0);
        end
        ctrl.steer = max(min(steer_cmd, 1.0), -1.0);
        vehicle.apply_control(ctrl);

        logs.input_log_accel(end+1) = accel_cmd;
        logs.input_log_steer(end+1) = steer_cmd;

        sim_time = sim_time + s.FIXED_DELTA_SECONDS;

        if done
            break;
        end
    end

    % --- Flush final ticks ---
    for i = 1:s.FLUSH_TICKS
        world.tick();
    end

    % --- Save logs ---
    fprintf('Saving data to %s...\n', s.DATA_DIR);
    logging_utils('save', logs, traj_arr, logs.traj_veh_x, logs.traj_veh_y, s.DATA_DIR);

    % --- Timing report ---
    if ~isempty(logs.planner_sol_time)
        fprintf('Avg planner time: %.4f ms\n', 1000 * mean(logs.planner_sol_time));
        fprintf('Max planner time: %.4f ms\n', 1000 * max(logs.planner_sol_time));
    end
    if ~isempty(logs.sol_time)
        fprintf('Avg MPC time: %.4f ms\n', 1000 * mean(logs.sol_time));
        fprintf('Max MPC time: %.4f ms\n', 1000 * max(logs.sol_time));
    end
    fprintf('Done!\n');
end

% -----------------------------------------------------------------
function ego = get_ego_state(vehicle, refPath, k, settle_steps, settle_offset)
% Read vehicle state from CARLA and convert to Frenet coordinates.

    ego.valid = false;

    tf    = vehicle.get_transform();
    vel   = vehicle.get_velocity();
    accel = vehicle.get_acceleration();
    ang   = vehicle.get_angular_velocity();

    psi = deg2rad(double(tf.rotation.yaw));
    x   = double(tf.location.x);
    y   = double(tf.location.y);

    if k < settle_steps
        x = x + settle_offset;
    end

    vx =  double(vel.x)*cos(psi) + double(vel.y)*sin(psi);
    vy = -double(vel.x)*sin(psi) + double(vel.y)*cos(psi);
    ax =  double(accel.x)*cos(psi) + double(accel.y)*sin(psi);
    wz = deg2rad(double(ang.z));

    kappa_glob = 0.0;
    if abs(vx) > 0.5
        kappa_glob = wz / vx;
    end

    try
        frenet = global2frenet(refPath, [x, y, psi, kappa_glob, vx, ax]);
    catch
        return;
    end

    s_val = frenet(1);
    ye = frenet(4);
    road = interpolate(refPath, s_val);
    yaw_road = road(3);

    ego.valid    = true;
    ego.x        = x;      ego.y    = y;
    ego.vx       = vx;     ego.vy   = vy;
    ego.wz       = wz;     ego.s    = s_val;
    ego.ye       = ye;     ego.epsi = wrap_to_pi(psi - yaw_road);
    ego.yaw_road = yaw_road;
end

% -----------------------------------------------------------------
function obs_struct = get_obstacles(traffic, predictor, ego, refPath, N, dt, ...
    max_obs, slots, min_dist, lookahead, near_lane_range, obs_L, obs_W, ...
    obs_len_scale, s_spawn, ego_vx)
% Build obstacle struct array for the planner.
%
%   EGO RESPONSIBILITY POLICY:
%     1. The ego vehicle is responsible to avoid collisions with vehicles
%        AHEAD (0 < d_fwd < lookahead) and in the NEAR LANES
%        (|d_lat| < near_lane_range, i.e. the ego lane plus adjacent lanes).
%     2. Vehicles BEHIND (d_fwd < 0), including those in the same lane,
%        are responsible to avoid the ego and are therefore NEVER treated
%        as obstacles here.
%
%   The filter below implements exactly that: an agent becomes an obstacle
%   only if it is ahead (d_fwd >= min_dist) and laterally close enough to
%   be in a near lane (d_lat < near_lane_range). Vehicles behind the ego
%   are excluded by the d_fwd >= min_dist test.
%
%   With a predictor, each predicted group of futures is one obstacle.
%   Without one, each car is one obstacle that keeps its lane offset and
%   its current acceleration.

    obs_struct = repmat(struct('L', 0, 'W', 0, 'V_x', 0, ...
        'P_x', -10*ones(N, 1), 'P_y', zeros(N, 1), 'prob', 0), slots, 1);

    if ~isempty(predictor)
        predictor.update();   % every step, so the model has each car's history
    end

    nearby = [];
    agents = traffic.agents;
    for i = 1:int64(py.len(agents))
        veh = agents{i}{'vehicle'};
        if ~logical(veh.is_alive); continue; end

        tf  = veh.get_transform();
        vel = veh.get_velocity();
        acc = veh.get_acceleration();
        ang = veh.get_angular_velocity();

        psi_v = deg2rad(double(tf.rotation.yaw));
        vx_v  =  double(vel.x)*cos(psi_v) + double(vel.y)*sin(psi_v);
        vy_v  = -double(vel.x)*sin(psi_v) + double(vel.y)*cos(psi_v);
        ax_v  =  double(acc.x)*cos(psi_v) + double(acc.y)*sin(psi_v);
        wz_v  = deg2rad(double(ang.z));
        kappa_v = 0.0;
        if abs(vx_v) > 0.5; kappa_v = wz_v / vx_v; end
        x_v = double(tf.location.x);
        y_v = double(tf.location.y);

        try
            frenet_v = global2frenet(refPath, [x_v, y_v, psi_v, kappa_v, vx_v, ax_v]);
        catch; continue; end

        s_v   = frenet_v(1);
        ye_v  = frenet_v(4);
        d_fwd = s_v - ego.s;
        d_lat = abs(ye_v - ego.ye);

        % Policy: obstacle only if AHEAD and in a NEAR LANE.
        %   - d_fwd >= min_dist  : ahead (behind/approaching-from-behind
        %     vehicles are never obstacles -- they are responsible for
        %     avoiding the ego)
        %   - d_fwd <  lookahead : within planning horizon
        %   - d_lat <  near_lane_range : ego lane + adjacent lanes
        if d_fwd >= min_dist && d_fwd < lookahead && d_lat < near_lane_range
            speed_v = hypot(vx_v, vy_v);
            nearby(end+1, :) = [s_v, ye_v, d_fwd, speed_v, ax_v, psi_v, double(veh.id)]; %#ok<AGROW>
        end
    end

    if isempty(nearby); return; end

    [~, ord] = sort(nearby(:, 3));
    nearby = nearby(ord(1:min(end, max_obs)), :);

    if ~isempty(predictor)
        car_ids = py.list(num2cell(int64(nearby(:, 7)')));
        cars = cell(predictor.predict(car_ids, dt, int32(N)));
    end

    slot = 0;
    for idx = 1:size(nearby, 1)
        s0  = nearby(idx, 1) - s_spawn;
        ye0 = nearby(idx, 2);
        spd = nearby(idx, 4);
        ax_v = nearby(idx, 5);

        if isempty(predictor)
            t = (0:N-1)' * dt;
            paths = {[s0 + spd * t + 0.5 * ax_v * t.^2, ye0 * ones(N, 1)]};
            probs = 1;
        else
            [paths, probs] = group_paths(cars{idx}, refPath, nearby(idx, 6), s_spawn);
        end

        % Length scaling uses EGO speed, matching python_port runner.py:
        %   L = base_length + scale * vx_body * DT_PLANNER
        for g = 1:numel(paths)
            slot = slot + 1;
            obs_struct(slot).L    = obs_L + obs_len_scale * ego_vx * dt;
            obs_struct(slot).W    = obs_W;
            obs_struct(slot).V_x  = spd;
            obs_struct(slot).P_x  = paths{g}(:, 1);
            obs_struct(slot).P_y  = paths{g}(:, 2);
            obs_struct(slot).prob = probs(g);
        end
    end
end

% -----------------------------------------------------------------
function [paths, probs] = group_paths(car, refPath, psi, s_spawn)
% Mean path of each predicted group of one car, as [s, ye] in the planner frame.
    groups = cell(car);
    paths = cell(1, numel(groups));
    probs = zeros(1, numel(groups));
    for g = 1:numel(groups)
        xy = double(groups{g}{'path'});
        n = size(xy, 1);
        frenet = global2frenet(refPath, [xy, psi * ones(n, 1), zeros(n, 3)]);
        paths{g} = [frenet(:, 1) - s_spawn, frenet(:, 4)];
        probs(g) = double(groups{g}{'prob'});
    end
end

% -----------------------------------------------------------------
function update_spectator(spectator, vehicle, height)
    tf = vehicle.get_transform();
    loc = py.carla.Location(pyargs('x', double(tf.location.x), ...
        'y', double(tf.location.y), 'z', double(tf.location.z) + height));
    spectator.set_transform(py.carla.Transform(loc, ...
        py.carla.Rotation(pyargs('pitch', -90.0))));
end

% -----------------------------------------------------------------
function out = wrap_to_pi(in)
    out = mod(in + pi, 2*pi) - pi;
end