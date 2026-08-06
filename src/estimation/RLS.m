classdef RLS < handle
%RLS  Recursive Least Squares parameter estimator.
%
%   Mirrors python_port/src/estimation/rls.py.
%
%   Estimates tire cornering stiffness parameters (Cf, Cr) online
%   from lateral dynamics measurements.
%
%   Properties:
%       theta         - estimated parameter vector (n x 1)
%       lambda_factor - forgetting factor (0 < lambda <= 1)
%       P             - covariance matrix (n x n)

    properties
        theta
        lambda_factor
        P
    end

    methods
        function obj = RLS(theta_init, p_init, lambda_factor)
            %RLS  Constructor.
            %
            %   obj = RLS(theta_init, p_init, lambda_factor)
            %
            %   Inputs:
            %       theta_init     - initial parameter vector (n x 1)
            %       p_init         - initial covariance scaling (scalar)
            %       lambda_factor  - forgetting factor (default 0.995)

            if nargin < 3 || isempty(lambda_factor)
                lambda_factor = 0.995;
            end

            obj.theta = double(theta_init(:));
            obj.lambda_factor = lambda_factor;
            obj.P = p_init * eye(numel(obj.theta));
        end

        function theta_out = step(obj, fi_k, y_k)
            %STEP  Perform one RLS update step.
            %
            %   theta_out = obj.step(fi_k, y_k)
            %
            %   Inputs:
            %       fi_k - regressor vector (n x 1)
            %       y_k  - measurement (scalar)
            %
            %   Outputs:
            %       theta_out - updated parameter vector (n x 1)

            fi_k = double(fi_k(:));

            % Kalman gain
            numerator = obj.P * fi_k;
            denominator = fi_k' * obj.P * fi_k + obj.lambda_factor;
            K = numerator / denominator;

            % Prediction error
            prediction_error = y_k - fi_k' * obj.theta;

            % Parameter update
            obj.theta = obj.theta + K * prediction_error;

            % Covariance update
            term_update = K * (fi_k' * obj.P);
            obj.P = (obj.P - term_update) / obj.lambda_factor;

            theta_out = obj.theta;
        end

        function reset(obj, theta_init, p_init)
            %RESET  Reset estimator state.
            if nargin < 2 || isempty(theta_init)
                theta_init = zeros(size(obj.theta));
            end
            if nargin < 3 || isempty(p_init)
                p_init = 1e5;
            end
            obj.theta = double(theta_init(:));
            obj.P = p_init * eye(numel(obj.theta));
        end
    end
end