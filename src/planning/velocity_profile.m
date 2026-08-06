function v_prof = velocity_profile(s_vec, kappa_vec, v_max)
%VELOCITY_PROFILE  Curvature-based velocity profile with forward/backward passes.
%
%   Mirrors python_port/src/planning/velocity_profile.py and the
%   velocity_profile helper in simulation_carla_frenet_matlab.m.
%
%   Inputs:
%       s_vec     - arc-length samples (m), column vector
%       kappa_vec - curvature at each sample (1/m), column vector
%       v_max     - maximum reference speed (m/s)
%
%   Outputs:
%       v_prof    - velocity profile at each sample (m/s)

    v_prof = v_max * ones(size(s_vec));

    % --- Curvature-limited speed ---
    for i = 1:numel(s_vec)
        k = abs(kappa_vec(i));
        if k > 0.01
            v_prof(i) = min(v_prof(i), max(sqrt(1.0 / (k + 1e-6)), 5.0));
        end
    end

    % --- Smooth with Gaussian filter ---
    v_prof = smoothdata(v_prof, 'gaussian', 61);

    % --- Backward pass (braking) ---
    a_brake = 5.0;
    for i = numel(s_vec)-1:-1:1
        ds = s_vec(i+1) - s_vec(i);
        if ds > 0
            v_prof(i) = min(v_prof(i), sqrt(v_prof(i+1)^2 + 2 * a_brake * ds));
        end
    end

    % --- Forward pass (acceleration) ---
    a_accel = 5.0;
    for i = 2:numel(s_vec)
        ds = s_vec(i) - s_vec(i-1);
        if ds > 0
            v_prof(i) = min(v_prof(i), sqrt(v_prof(i-1)^2 + 2 * a_accel * ds));
        end
    end
end