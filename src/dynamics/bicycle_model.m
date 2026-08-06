function [A, B] = bicycle_model(Xe, Ue, p)
%BICYCLE_MODEL  Linearized dynamic bicycle model in Frenet coordinates.
%
%   Wrapper around vehicle_models/lin_dynamic_bicycle_frenet.m.
%
%   Mirrors python_port/src/dynamics/bicycle_model.py (Ap_func, Bp_func).
%   In the Python port, CasADi is used for symbolic Jacobian computation.
%   In the MATLAB core, we use the existing numerical linearization
%   (lin_dynamic_bicycle_frenet.m) which calls dynamic_bicycle_frenet.m.
%
%   The vehicle_models/ folder must be on the MATLAB path (main.m adds it).
%
%   Inputs:
%       Xe - equilibrium state [vx; vy; wz; ye; epsi; s] (6 x 1)
%       Ue - equilibrium input [accel; delta] (2 x 1)
%       p  - parameter vector [Cf; Cr; kappa] (3 x 1)
%
%   Outputs:
%       A - state Jacobian (6 x 6)
%       B - input Jacobian (6 x 2)

    [A, B] = lin_dynamic_bicycle_frenet(Xe, Ue, p);
end