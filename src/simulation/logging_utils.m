function logs = logging_utils(action, varargin)
%LOGGING_UTILS  Initialize and save simulation logs.
%
%   Mirrors python_port/src/simulation/logging_utils.py.
%
%   Usage:
%       logs = logging_utils('init');              % initialize log struct
%       logging_utils('save', logs, traj_arr, ...  % save logs to files
%           traj_veh_x, traj_veh_y, output_dir);

    switch action
        case 'init'
            logs = init_logs();
        case 'save'
            logs = varargin{1};
            traj_arr = varargin{2};
            traj_veh_x = varargin{3};
            traj_veh_y = varargin{4};
            output_dir = varargin{5};
            save_logs(logs, traj_arr, traj_veh_x, traj_veh_y, output_dir);
        otherwise
            error('logging_utils: unknown action "%s"', action);
    end
end

% -----------------------------------------------------------------
function logs = init_logs()
%INIT_LOGS  Create an empty log struct.

    logs = struct();
    logs.log_vx = [];
    logs.log_vx_ref = [];
    logs.log_ye = [];
    logs.log_epsi = [];
    logs.log_time = [];
    logs.input_log_accel = [];
    logs.input_log_steer = [];
    logs.traj_veh_x = [];
    logs.traj_veh_y = [];
    logs.inputs = [];
    logs.states = [];
    logs.log_ay = [];
    logs.tracking_ref = [];
    logs.param_history = [];
    logs.cov_history = [];
    logs.sol_time = [];
    logs.planner_sol_time = [];
    logs.debug_log = struct('time', {}, 's_ego', {}, 'vx_ego', {}, ...
        's_planner', {}, 'vx_planner', {});
    logs.obstacle_log = {};
end

% -----------------------------------------------------------------
function save_logs(logs, traj_arr, traj_veh_x, traj_veh_y, output_dir)
%SAVE_LOGS  Write all log arrays to text files.

    % Ensure output directory exists
    if ~exist(output_dir, 'dir')
        mkdir(output_dir);
    end

    % Reference trajectory
    writematrix(traj_arr, fullfile(output_dir, 'traj_ref.txt'));

    % Vehicle trajectory
    traj_veh = [traj_veh_x(:), traj_veh_y(:)];
    writematrix(traj_veh, fullfile(output_dir, 'traj_veh.txt'));

    % Control inputs
    min_len = min([numel(logs.input_log_accel), ...
                   numel(logs.log_vx), ...
                   numel(logs.log_time)]);

    if min_len > 0
        control_inputs = [logs.input_log_accel(1:min_len), ...
                          logs.input_log_steer(1:min_len)];
        writematrix(control_inputs, fullfile(output_dir, 'control_inputs_dynamic.txt'));

        % Velocity logs
        vel_logs = [logs.log_time(1:min_len), ...
                    logs.log_vx(1:min_len), ...
                    logs.log_vx_ref(1:min_len)];
        writematrix(vel_logs, fullfile(output_dir, 'velocity_logs.txt'), ...
            'WriteMode', 'overwrite');

        % Tracking logs
        track_logs = [logs.log_time(1:min_len), ...
                      logs.log_ye(1:min_len), ...
                      logs.log_epsi(1:min_len)];
        writematrix(track_logs, fullfile(output_dir, 'tracking_logs.txt'));
    end

    % Obstacle log
    fid = fopen(fullfile(output_dir, 'obstacle_log.txt'), 'w');
    if fid ~= -1
        fprintf(fid, 'time[s] s_ego[m] num_obstacles obs1_s obs1_ye obs1_dist obs2_s obs2_ye obs2_dist obs3_s obs3_ye obs3_dist obs4_s obs4_ye obs4_dist\n');
        for i = 1:numel(logs.obstacle_log)
            entry = logs.obstacle_log{i};
            line = sprintf('%.3f %.2f %d', entry.time, entry.s_ego, entry.num_obstacles);
            for j = 1:min(length(entry.obstacles), 4)
                obs = entry.obstacles{j};
                line = [line, sprintf(' %.2f %.2f %.2f', obs.s, obs.ye, obs.dist)];
            end
            for j = (length(entry.obstacles)+1):4
                line = [line, ' 0.00 0.00 0.00'];
            end
            fprintf(fid, '%s\n', line);
        end
        fclose(fid);
    end

    % Debug state log
    fid = fopen(fullfile(output_dir, 'debug_state_log.txt'), 'w');
    if fid ~= -1
        fprintf(fid, 'time[s] s_ego[m] vx_ego[m/s] s_planner[m] vx_planner[m/s]\n');
        for i = 1:numel(logs.debug_log)
            dbg = logs.debug_log(i);
            fprintf(fid, '%.3f %.2f %.2f %.2f %.2f\n', ...
                dbg.time, dbg.s_ego, dbg.vx_ego, dbg.s_planner, dbg.vx_planner);
        end
        fclose(fid);
    end

    % Y_ref (tracking reference)
    if ~isempty(logs.tracking_ref)
        writematrix(logs.tracking_ref, fullfile(output_dir, 'Y_ref.txt'));
    end

    fprintf('Logs saved to %s\n', output_dir);
end