function [A, B] = lateral_bicycle_model(vx)

% Vehicle Parameters
m = 1845;      % mass
J = 2747;      % yaw inertia
L_f = 1.168;     % half wheelbase
L_r = 1.836;     % half wheelbase
c_f = 70375;   % cornering stiffness
c_r = 70375;   % cornering stiffness


% Protection for low speed (singularity)
if abs(vx) < 0.1
    vx = 0.1;
end

% --- Auxiliary Terms for Dynamics (to keep Matrix A clean) ---
% Lateral Force derivatives
dfy_dvy = -(c_f + c_r) / (m * vx);
dfy_dw  = ((L_r * c_r - L_f * c_f) / (m * vx)) - vx;

% Yaw Moment derivatives
dm_dvy  = (L_r * c_r - L_f * c_f) / (J * vx);
dm_dw   = -(L_f^2 * c_f + L_r^2 * c_r) / (J * vx);

% --- Matrix A (6x6) ---
% Rows correspond to: [dot_X, dot_Y, dot_psi, dot_vx, dot_vy, dot_w]
% Cols correspond to: [X,     Y,     psi,     vx,     vy,     w]

A = [0,  vx,  1, 0;       % dot_Y
     0, 0, 0, 1;       % dot_psi
     0, 0,   dfy_dvy, dfy_dw;  % dot_vy
     0, 0,    dm_dvy, dm_dw];  % dot_w

% --- Matrix B (6x2) ---
% Rows correspond to: [dot_X ... dot_w]
% Cols correspond to: [ax, delta_f]

B = [0;                % dot_Y
     0;                % dot_psi
     c_f / m;                % dot_vy
     (L_f * c_f) / J];       % dot_w

end