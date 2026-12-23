classdef PathPlanningMPC < handle
    % High-level MPC path planner with MIQP obstacle avoidance.
    % Delta-state (incremental) formulation.
    %
    % solve() returns the ABSOLUTE control input Uk.
    % The caller is responsible for advancing the state:
    %   planner_state = Ad1 * planner_state + Bd1 * Uk;
    properties
        N; M
        Ad1; Bd1; Cd1; Dd1
        Q_miqp; R_miqp
        Phi; Phi_x; Phi_y; Gn; Aqp; Hqp
        Umin; Umax; Ndec; NvarU; G
        C_1; obs
        last_Uk    % last absolute control input (accumulates du steps)
        last_DXk = []  % state change in the last step
    end

    methods
        function obj = PathPlanningMPC(obs, C_1, Ad1, Bd1, Cd1, Dd1, N, M, Q_miqp, R_miqp)
            obj.obs    = obs;    obj.C_1    = C_1;
            obj.Ad1    = Ad1;    obj.Bd1    = Bd1;
            obj.Cd1    = Cd1;    obj.Dd1    = Dd1;
            obj.N      = N;      obj.M      = M;
            obj.Q_miqp = Q_miqp; obj.R_miqp = R_miqp;
            obj.last_Uk = zeros(size(Bd1, 2), 1);
            obj.build_matrices();
        end

        function build_matrices(obj)
            n_obs = max(numel(obj.obs), 1);
            [obj.Phi, obj.Phi_x, obj.Phi_y, obj.Gn, obj.Aqp, obj.Hqp, ...
             obj.Umin, obj.Umax, obj.Ndec, obj.NvarU, obj.G] = ...
                matrices_ss_dx_mimo_constraints_car_path_planning( ...
                    obj.Ad1, obj.Bd1, obj.Cd1, obj.N, obj.M, ...
                    obj.Q_miqp, obj.R_miqp, n_obs);
        end

        function [Uk, x_pred, sol] = solve(obj, yref, Xk)
            % Inputs:
            %   yref - [q x 1] constant reference output or [q x N] horizon reference
            %   Xk   - [n x 1] current planner state
            %
            % Outputs:
            %   Uk     - [p x 1] absolute control to apply this step
            %   x_pred - [q x N] predicted output trajectory
            %   sol    - raw solver struct

            p = size(obj.Bd1, 2);
            q = size(obj.Cd1, 1);
            n = size(obj.Ad1, 1);

            % Current output
            yk = obj.Cd1 * Xk;

            % DXk: how much the state changed in the last step.
            % On the first call, assume it was already moving at the current speed.
            if isempty(obj.last_DXk)
                obj.last_DXk = obj.Ad1 * Xk + obj.Bd1 * obj.last_Uk - Xk;
            end
            DXk = obj.last_DXk;

            % Pack inputs as the solver expects: [yref; DXk; yk; Uk_prev]
            yref = double(yref);
            if isequal(size(yref), [q, 1])
                yref = repmat(yref, 1, obj.N);
            elseif isequal(numel(yref), q * obj.N)
                yref = reshape(yref, q, obj.N);
            else
                error('PathPlanningMPC.solve: invalid yref size [%s].', mat2str(size(yref)));
            end

            inputs = [yref(:); DXk(:); yk(:); obj.last_Uk(:)];

            % Road limits for the car's centre: road edges (-12.25 and 1.75 m)
            % minus half the car's width (1 m), so the whole car stays on the road
            sol = mpc_ss_dx_mimo_constraints_car_path_planning( ...
                inputs, ...
                obj.Phi, obj.Phi_x, obj.Phi_y, ...
                obj.Ndec, obj.NvarU, ...
                obj.Gn, obj.Hqp, obj.Aqp, ...
                p, q, n, obj.M, obj.N, ...
                obj.Umin, obj.Umax, ...
                obj.obs, obj.C_1, obj.G, -11.25, 0.75);

            % Accumulate control increment -> absolute input
            obj.last_Uk = obj.last_Uk + sol.duk;
            Uk     = obj.last_Uk;
            obj.last_DXk = obj.Ad1 * Xk + obj.Bd1 * Uk - Xk;
            x_pred = sol.x;
        end

        function update_obstacles(obj, obs)
            % Update the obstacle struct array used by the planner.
            obj.obs = obs;
        end

        function reset(obj)
            obj.last_Uk = zeros(size(obj.Bd1, 2), 1);
            obj.last_DXk = [];
        end
    end
end