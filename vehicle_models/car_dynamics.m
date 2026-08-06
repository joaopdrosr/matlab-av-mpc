function sys = car_dynamics(~, X, U)
 
% Variables atribution (states)

px = X(1); py = X(2); psi = X(3); vx = X(4); vy = X(5); w = X(6);

% Variables atribution (control)

a_x = U(1);              % Longitudinal acceleration
delta_f = U(2);            % Steering
F_x = a_x;         % Longitudinal force
% Vehicle Parameters

m = 1845;      % mass
J = 1301;      % yaw inertia
L_f = 1.168;     % half wheelbase
L_r = 1.836;     % half wheelbase
c_f = 20000;   % cornering stiffness
c_r = 20000;   % cornering stiffness


alfha_f = delta_f - atan2((L_f*w + vy),(vx));

alfha_r = atan2((L_r*w - vy),(vx));

% Linear tire model

F_y_f = c_f*alfha_f;
F_y_r = c_r*alfha_r;

X_dot = [vx*cos(psi) - vy*sin(psi);
         vx*sin(psi) + vy*cos(psi);
         w];

V_dot = [a_x + vy*w - (1/m)*(F_y_f*sin(delta_f));  
         (1/m)*(F_y_r + F_y_f*cos(delta_f) - m*vx*w);
         (1/J)*(F_y_f*L_f*cos(delta_f) - F_y_r*L_r)];
         
         

sys = [X_dot; V_dot];