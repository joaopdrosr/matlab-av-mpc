function sys = dynamic_bicycle_frenet(~, X, U, p)
 
% Variables atribution (states)

vx = X(1); vy = X(2); w = X(3); ye = X(4); epsi = X(5); s = X(6); %#ok<NASGU>

% Variables atribution (control)

a_x = U(1);              % Longitudinal acceleration
delta_f = U(2);          % Steering
kappa = p(3);

% Vehicle Parameters

m = 1845;      % mass
J = 2747;      % yaw inertia
L_f = 1.168;   % half wheelbase
L_r = 1.836;   % half wheelbase
c_f = p(1);    % cornering stiffness
c_r = p(2);    % cornering stiffness

if vx < 1.0
    vx_safe = 1.0;
else
    vx_safe = vx;
end

alfha_f = delta_f - atan((L_f*w + vy) / vx_safe);
alfha_r = -atan((vy - L_r*w) / vx_safe);

% Linear tire model

F_y_f = c_f*alfha_f;
F_y_r = c_r*alfha_r;

V_dot = [a_x + vy*w - (1/m)*(F_y_f*sin(delta_f));
         (1/m)*(F_y_r + F_y_f*cos(delta_f) - m*vx*w);
         (1/J)*(F_y_f*L_f*cos(delta_f) - F_y_r*L_r)];

term_curv = 1 - ye*kappa;

Frenet_dot = [vx*sin(epsi) + vy*cos(epsi);
              w - kappa*((vx*cos(epsi) - vy*sin(epsi)) / term_curv);
              (vx*cos(epsi) - vy*sin(epsi)) / term_curv];
         
sys = [V_dot; Frenet_dot];
end
