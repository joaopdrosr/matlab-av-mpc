function [lane_wps, traj_arr, refPath, s_vec, kappa_vec, theta_vec, vx_vec] = ...
    reference_path(world, spawn, s)
%REFERENCE_PATH  Build the reference route and Frenet coordinate system.
%
%   Mirrors python_port/src/planning/reference_path.py and the reference-path
%   section of simulation_carla_frenet_matlab.m.
%
%   Uses MATLAB's native referencePathFrenet (Navigation Toolbox) directly --
%   no Python wrapper (matlab_frenet.py) is needed in the MATLAB core.
%
%   Inputs:
%       world  - py.carla.World handle
%       spawn  - py.carla.Transform (spawn point)
%       s      - settings struct (from config/settings.m)
%
%   Outputs:
%       lane_wps   - cell array of py.carla.Waypoint objects along the route
%       traj_arr   - Nx3 array [x, y, yaw] of waypoints
%       refPath    - MATLAB referencePathFrenet object
%       s_vec      - arc-length samples (m)
%       kappa_vec  - curvature at each sample (1/m)
%       theta_vec  - heading angle at each sample (rad)
%       vx_vec     - velocity profile at each sample (m/s)

    % --- Build waypoints along the road ---
    [lane_wps, traj_arr] = build_waypoints(world, spawn, s.DIST_STEP, s.TOTAL_LENGTH);

    % --- Build MATLAB referencePathFrenet object ---
    %   Only X, Y columns are used (yaw is dropped), matching the MATLAB script.
    refPath = referencePathFrenet(traj_arr(:,1:2), 'DiscretizationDistance', 1.0);

    % --- Sample arc-length, curvature, heading along the path ---
    L = refPath.PathLength;
    s_vec = (0:1.0:L).';
    ref_data = interpolate(refPath, s_vec);

    % MATLAB interpolate columns: [s, rho, theta, kappa, ...]
    kappa_vec = ref_data(:, 4);
    theta_vec = ref_data(:, 3);

    % --- Velocity profile ---
    vx_vec = velocity_profile(s_vec, kappa_vec, s.VX_REF);

    fprintf('Reference path built: %d waypoints, length = %.1f m\n', ...
        size(traj_arr, 1), L);
end

% -----------------------------------------------------------------
function [lane_wps, traj_arr] = build_waypoints(world, spawn, dist_step, total_length)
% Follow the road from spawn and collect waypoints every dist_step meters.
    carla_map = world.get_map();
    wp = carla_map.get_waypoint(spawn.location, pyargs( ...
        'project_to_road', true, 'lane_type', py.getattr(py.carla.LaneType, 'Driving')));

    lane_wps = {wp};
    traveled = 0.0;
    while traveled < total_length
        next = lane_wps{end}.next(dist_step);
        if int64(py.len(next)) == 0
            break;
        end
        % At junctions prefer going straight
        if int64(py.len(next)) > 1
            yaw0 = double(lane_wps{end}.transform.rotation.yaw);
            diffs = arrayfun(@(i) abs(mod(double(next{i}.transform.rotation.yaw) - yaw0 + 180, 360) - 180), ...
                1:int64(py.len(next)));
            [~, best] = min(diffs);
            wp_next = next{best};
        else
            wp_next = next{1};
        end
        lane_wps{end+1} = wp_next; %#ok<AGROW>
        traveled = traveled + dist_step;
    end

    traj_arr = zeros(numel(lane_wps), 3);
    for i = 1:numel(lane_wps)
        tf = lane_wps{i}.transform;
        traj_arr(i, :) = [double(tf.location.x), double(tf.location.y), double(tf.rotation.yaw)];
    end
end