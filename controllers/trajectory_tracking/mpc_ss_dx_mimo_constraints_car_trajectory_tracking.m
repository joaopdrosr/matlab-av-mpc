function sys = mpc_ss_dx_mimo_constraints_car_trajectory_tracking(inputs,Phi_t,Gn_t,Hqp_t,Aqp_t,p_t,q_t,n_t,M,Nt,Umin_t,Umax_t)

% Input parameters:
% Phi: Column vector (N x 1) --> [CA;CA^2; ... ; CA^N]
% Gn: Normalized Dynamic matrix
% Hqp,Aqp: H,A matrices for use with the Quadprog function
% dumax,dumin,umax,umin,ymax,ymin: Constraints
% M: Control Horizon
% N: Prediction Horizon  
% T: Sampling period
%
% Input variables (in this order): yref(k), dx(k), y(k), u(k-1)
%
% Author: �caro Bezerra Viana

yref = inputs(1:q_t); % yref(k)
dxk = inputs(q_t+1:q_t+n_t);  % dx(k)
yk = inputs(q_t+n_t+1:q_t+n_t+q_t); % y(k)
uk1 = inputs(q_t+n_t+q_t+1:q_t+n_t+q_t+p_t); %u(k-1)

xik = [dxk;yk]; % Augmented state xi(k)

% % % Future values of the reference
Yref = repmat(yref,Nt,1);

% % Free response
F = Phi_t*xik;

% Adaptation of the control constraints:
column = eye(3);

Uk1 = uk1;
for i=2:M
    column = [column; eye(3)];
    Uk1 = [Uk1; uk1];
end    

% Optimal control calculation
%==========================================================================
bqp_t = [Umax_t-Uk1;Uk1-Umin_t];
%==========================================================================

fqp_t = 2*Gn_t'*(F - Yref);

%CPLEX Solution (Quadratic programming)
%==========================================================================

%

Hqp_t = (Hqp_t+Hqp_t')/2;

options = optimset('Algorithm','interior-point-convex','LargeScale','off','Display','off','ScaleProblem','obj-and-constr'); 
%options = optimset('Algorithm','interior-point-convex','LargeScale','on','Display','off');

DUk = quadprog(Hqp_t,fqp_t,Aqp_t,bqp_t,[],[],[],[],[],options);

%CVX Solution
%==========================================================================
%  cvx_begin
%      variable DUk(30);
  
%      minimize (0.5*DUk'*Hqp*DUk + fqp'*DUk);
  
%      subject to
  
%         Aqp*DUk <= bqp;
%  cvx_end
%==========================================================================

sys =  DUk(1:p_t); % Output of the function (increment in the p controls)

end