function [Phi,Phi_x,Phi_y,Gn,Aqp,Hqp,Umin,Umax,Ndec,NvarU,G,G_x,G_y] = matrices_ss_dx_mimo_constraints_car_path_planning(A,B,C,N,M,mu,rho,n_obs);
% Case MPC Path-Planning
% Input parameters:
%    - Model matrix: A, B, C
%    - Prediction horizon: N
%    - Control horizon: M
%    - Weight vector of the output error: mu
%    - Weight vector of the control: rho
%
% n_obs: numero de obstaculos (NOVO parametro -- antes a formulacao so
% suportava 1 obstaculo, pois Ndec e Aqp eram montados com tamanho fixo
% 4*N, e todos os obstaculos compartilhariam as mesmas variaveis binarias)

mdec = 4;                         % number of decision variables
NvarU = 2*M;                      % number of optimization variables
Ndec = mdec*N*n_obs;              % CORRIGIDO: agora escala com o numero de obstaculos (n_obs)
n = size(A,1); %n = number of lines of the matrix A. (n states)
p = size(B,2); %p = number of lines of the matrix B. (p control signals)
q = size(C,1); %q = number of lines of the matrix C. (q outputs)
At = [A zeros(n,q);C*A eye(q)];
Bt = [B;C*B];
Ct = [zeros(q,n) eye(q)];
% Dynamic matrix
G = zeros(q*N,p*M);
G_x = zeros(1*N,p*M);
G_y = zeros(1*N,p*M);
for i = 1:N
for j = 1:min(i,M)
       G(1+(i-1)*q:i*q , 1+(j-1)*p:j*p) = Ct*(At^(i-j))*Bt;
       G_x = G(1:4:N*q,1:M*p);
       G_y = G(3:4:N*q,1:M*p);
end
end
% Matrix phi (f = phi*x(k) - free response) in function of the matrix A
Phi   = Ct*At;
Phi_x = zeros(size(Phi,1),size(Phi,2));
Phi_y = zeros(size(Phi,1),size(Phi,2));
Phi_x = Phi(1:4:size(Phi,1),1:size(Phi,2));
Phi_y = Phi(3:4:size(Phi,1),1:size(Phi,2));
for i = 2:N
    Phi   = [Phi;Ct*At^i];
    Phi_x = Phi(1:4:size(Phi,1),1:size(Phi,2));
    Phi_y = Phi(3:4:size(Phi,1),1:size(Phi,2));
end
Q = diag(mu);
R = diag(rho);
Qbar = Q;
for i = 2:N
    Qbar = blkdiag(Qbar,Q);
end
Rbar = R;
for j = 2:M
    Rbar = blkdiag(Rbar,R);
end
Gn = Qbar*G;
% Hessian matrix of the cost function formulation
Hqp = 2*(G'*Qbar*G + Rbar);
% Constraints values on the control signal
umin = [-10 -2.5]';     % [m/s^2]
umax = [10 2.5]';       % [m/s^2]
% Control constraints
Umin = umin;
Umax = umax;
for i=2:M,
    Umin = [Umin; umin];
    Umax = [Umax; umax];
end
column = eye(2);
for i=2:M,
    column = [column; eye(2)];
end
Tn = column;
for i=2:M,
    column = [zeros(2,2); column];
    Tn = [Tn column(1:2*M,:)];
end
% Implementation of the obstacle avoidance constraints
Mi = 10000;    % large constant value
% CORRIGIDO: C_aux/D_aux/S_ineq replicados por obstaculo. G_x,G_y sao os
% mesmos para qualquer obstaculo (dinamica do veiculo nao muda), mas cada
% obstaculo precisa do seu proprio conjunto de 4*N binarios -- do
% contrario dois obstaculos disputariam as mesmas variaveis binarias.
C_aux_1obs = [-G_x; G_x;-G_y;G_y];
linha = 4*size(G_x,1);
C_aux = repmat(C_aux_1obs, n_obs, 1);
D_aux = -Mi*eye(linha*n_obs,Ndec);
S_ineq = [C_aux D_aux];
% E_aux: soma dos 4 binarios de cada (obstaculo,passo) <= 3 -- CORRIGIDO
% para cobrir todos os obstaculos, nao so o primeiro
E_aux = zeros(N*n_obs,Ndec);
for k = 1:n_obs
    base = 4*N*(k-1);
    for i = 1:N
        E_aux(N*(k-1)+i, base+i)     = 1;
        E_aux(N*(k-1)+i, base+N+i)   = 1;
        E_aux(N*(k-1)+i, base+2*N+i) = 1;
        E_aux(N*(k-1)+i, base+3*N+i) = 1;
    end
end
% NOVO: restricoes de limite de via (convexas, sem binario)
Lane_aux = [-G_y;G_y];
Lane_zeros = zeros(size(Lane_aux,1),Ndec);
% Left side of the obstacle avoidance constraints
%==========================================================================
% Left side of the constraints
Aqp = [Tn zeros(NvarU,Ndec);-Tn zeros(NvarU,Ndec); S_ineq; zeros(N*n_obs,NvarU) E_aux; Lane_aux Lane_zeros];
%==========================================================================


