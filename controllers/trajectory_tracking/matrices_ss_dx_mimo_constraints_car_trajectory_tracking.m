function [Phi_t,Gn_t,Aqp_t,Hqp_t,Umin_t,Umax_t] = matrices_ss_dx_mimo_constraints_car_trajectory_tracking(Ad,Bd,Cd,Nt,M,mu,rho, umin, umax)


% Case Trajectory Tracking
% Input parameters:
%    - Model matrix: A, B, C 
%    - Prediction horizon: N
%    - Control horizon: M
%    - Weight vector of the tracking error: mu
%    - Weight vector of the control: rho

n = size(Ad,1); %n = number of lines of the matrix A. (n states)
p = size(Bd,2); %p = number of lines of the matrix B. (p control signals)
q = size(Cd,1); %q = number of lines of the matrix C. (q outputs)

At = [Ad zeros(n,q);Cd*Ad eye(q)];
Bt = [Bd;Cd*Bd];
Ct = [zeros(q,n) eye(q)]; 

% Dynamic matrix

G = zeros(q*Nt,p*M); 
for i = 1:Nt
   for j = 1:min(i,M)
       G(1+(i-1)*q:i*q , 1+(j-1)*p:j*p) = Ct*(At^(i-j))*Bt;
   end
end

% Matrix phi (f = phi*x(k) - free response) in function of the matrix A

Phi_t   = Ct*At;
for i = 2:Nt
    Phi_t   = [Phi_t;Ct*At^i];
end

Q = diag(mu);
R = diag(rho);
Qbar = Q;
for i = 2:Nt
    Qbar = blkdiag(Qbar,Q);
end
Rbar = R;
for j = 2:M
    Rbar = blkdiag(Rbar,R);
end

Gn_t = Qbar*G;

Hqp_t = 2*(G'*Qbar*G + Rbar);


% Control constraints

Umin_t = umin;
Umax_t = umax;
for i=2:M
    Umin_t = [Umin_t; umin];
    Umax_t = [Umax_t; umax];
end

column = eye(p);
for i=2:M
    column = [column; eye(p)];  
end
Tn = column;
for i=2:M
    column = [zeros(p,p); column];
    Tn = [Tn column(1:p*M,:)];
end

%==========================================================================
Aqp_t = [Tn;-Tn];
%==========================================================================

