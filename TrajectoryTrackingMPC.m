classdef TrajectoryTrackingMPC < handle
    % =========================================================================
    % TrajectoryTrackingMPC - Low-level MPC trajectory tracking
    %
    % Implements the delta-state (incremental) MPC formulation for trajectory
    % tracking. The inputs vector passed to the QP solver follows the reference
    % convention exactly:
    %   inputs = [yref; DXk; yk; Uk]
    % where:
    %   yref  - output reference at current step
    %   DXk   - full state increment: Xk_current - Xk_previous
    %   yk    - current output (Cd * Xk)
    %   Uk    - current (last applied) control input
    % =========================================================================
    properties
        N2          % prediction horizon
        M2          % control horizon
        Ac          % continuous state matrix (kept for reference)
        Bc          % continuous input matrix (kept for reference)
        Ad          % discrete state matrix
        Bd          % discrete input matrix
        Cd          % output matrix
        Dd          % feedthrough matrix
        Q           % output weighting vector
        R           % input weighting vector
        umin        % lower bound on absolute control
        umax        % upper bound on absolute control
        Phi_t       % MPC prediction matrix
        Gn_t        % constraint matrix
        Aqp_t       % QP inequality matrix
        Hqp_t       % QP Hessian
        Umin_t      % lower bound on control increments (QP)
        Umax_t      % upper bound on control increments (QP)
        last_Xk     % last full state (for DXk = Xk - Xk_prev)
        last_DXk     % last output
        last_Uk     % last applied control
    end

    methods
        function obj = TrajectoryTrackingMPC(Ac, Bc, Ad, Bd, Cd, Dd, N2, M2, Q, R, umin, umax)
            % Constructor.  Ac, Bc, Ad, Bd, Cd, Dd are required.
            % Defaults for tuning parameters match the reference script.
            assert(nargin >= 6 && ~isempty(Ad) && ~isempty(Bd) && ...
                   ~isempty(Cd) && ~isempty(Dd), ...
                'TrajectoryTrackingMPC: Ad, Bd, Cd, Dd must be provided.');

            if nargin < 7  || isempty(N2),   N2   = 20;                    end
            if nargin < 8  || isempty(M2),   M2   = 5;                     end
            if nargin < 9  || isempty(Q),    Q    = [1.; 1.; 1.];          end
            if nargin < 10 || isempty(R),    R    = [20/(5*1845); 20];     end
            if nargin < 11 || isempty(umin)
                umin = [-5; -5*(pi/180)];
            end
            if nargin < 12 || isempty(umax)
                umax = [ 5;  5*(pi/180)];
            end

            obj.Ac   = Ac;
            obj.Bc   = Bc;
            obj.Ad   = Ad;
            obj.Bd   = Bd;
            obj.Cd   = Cd;
            obj.Dd   = Dd;
            obj.N2   = N2;
            obj.M2   = M2;
            obj.Q    = Q;
            obj.R    = R;
            obj.umin = umin;
            obj.umax = umax;

            obj.initialize();
        end

        % -----------------------------------------------------------------
        function initialize(obj)
            % Build QP matrices and initialise internal state to zero.
            obj.build_matrices();
            obj.reset();
        end

        % -----------------------------------------------------------------
        function set_model(obj, Ad, Bd)
            % Change the prediction model and keep the internal state.
            obj.Ad = Ad;
            obj.Bd = Bd;
            obj.build_matrices();
        end

        % -----------------------------------------------------------------
        function build_matrices(obj)
            [obj.Phi_t, obj.Gn_t, obj.Aqp_t, obj.Hqp_t, obj.Umin_t, obj.Umax_t] = ...
                matrices_ss_dx_mimo_constraints_car_trajectory_tracking( ...
                    obj.Ad, obj.Bd, obj.Cd, obj.N2, obj.M2, ...
                    obj.Q, obj.R, obj.umin, obj.umax);
        end

        % -----------------------------------------------------------------
        function [Uk, duk] = solve(obj, yref, Xk)
            % SOLVE  Run one MPC step.
            %
            %   [Uk, duk] = obj.solve(yref, Xk)
            %
            %   Inputs:
            %     yref - [q x 1] output reference vector
            %     Xk   - [n x 1] current full state (from model / sensors)
            %
            %   Outputs:
            %     Uk   - [p x 1] absolute control input to apply
            %     duk  - [p x 1] control increment (for diagnostics)
            %
            % Input vector convention (matches reference script exactly):
            %   inputs = [yref; DXk; yk; Uk_prev]
            % where DXk = Xk_current - Xk_previous  (full state increment)

            % --- Compute current output and state increment ---
            yk  = obj.Cd * Xk;
            DXk = obj.last_DXk;    % full state delta (matches reference: DXk2 = xk2 - Xk2)

            % --- Build solver input vector ---
            p_t = size(obj.Bd, 2);
            q_t = size(obj.Cd, 1);
            n_t = size(obj.Ad, 1);

            inputs = [yref(:); DXk; yk; obj.last_Uk];

            % --- Call QP solver ---
            duk = mpc_ss_dx_mimo_constraints_car_trajectory_tracking( ...
                inputs, ...
                obj.Phi_t, obj.Gn_t, obj.Hqp_t, obj.Aqp_t, ...
                p_t, q_t, n_t, ...
                obj.M2, obj.N2, ...
                obj.Umin_t, obj.Umax_t);

            % --- Update incremental control and internal memory ---
            obj.last_Uk = obj.last_Uk + duk;
            Uk          = obj.last_Uk;

            % Store current values for next iteration delta computation
            obj.last_Xk = Xk;
            yk1 = obj.Ad*Xk + obj.Bd*Uk;
            obj.last_DXk = yk1 - Xk;
        end

        % -----------------------------------------------------------------
        function reset(obj)
            % Reset internal state (useful between episodes / scenarios).
            n_t = size(obj.Ad, 1);
            p_t = size(obj.Bd, 2);
            q_t = size(obj.Cd, 1);
            obj.last_Xk = zeros(n_t, 1);
            obj.last_Uk = zeros(p_t, 1);
            obj.last_DXk = zeros(n_t, 1);
        end
    end
end