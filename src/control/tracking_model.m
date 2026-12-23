function [Ac, Bc, Ad, Bd] = tracking_model(vx, s)
%TRACKING_MODEL  Bicycle model for the tracking MPC, linearized at speed vx.
%
%   Ac, Bc - continuous matrices
%   Ad, Bd - discrete matrices (zero-order hold, s.DT_MPC)

    xo = [vx; 0; 0; 0; 0; 0];
    [Ac, Bc] = lin_dynamic_bicycle_frenet(xo, [0; 0], [s.C_f; s.C_r; 0.0]);
    sys = c2d(ss(Ac, Bc, eye(6), zeros(6, 2)), s.DT_MPC, 'zoh');
    Ad = sys.A;
    Bd = sys.B;
end
