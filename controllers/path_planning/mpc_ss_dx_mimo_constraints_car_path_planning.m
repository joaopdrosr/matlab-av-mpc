function sys = mpc_ss_dx_mimo_constraints_car_path_planning(inputs,Phi_p,Phi_x,Phi_y,Ndec,NvarU,Gn,Hqp,Aqp,p,q,n,M,N,Umin,Umax,obstacles,C_1,G,y_road_min,y_road_max);

% Input parameters:
% Phi: Column vector (N x 1) --> [CA;CA^2; ... ; CA^N]
% Gn: Normalized Dynamic matrix
% Hqp,Aqp: H,A matrices for use with the cplexmiqp function
% dumax,dumin,umax,umin,ymax,ymin: Constraints
% M: Control Horizon
% N: Prediction Horizon
% T: Sampling period
%
% Input variables (in this order): yref(k), dx(k), y(k), u(k-1)
%
% Author: Ícaro Bezerra Viana
%
% G_x,G_y: NOVOS parametros -- retornados agora por matrices_ss_dx_mimo_
% constraints_car_path_planning. y_road_min,y_road_max: NOVOS parametros,
% vetores (N x 1) com os limites laterais da via em cada passo.

a=cputime;

% [Phi,Phi_x,Phi_y,Gn,Aqp,Hqp,Umin,Umax,Ndec,NvarU,G] = matrices_ss_dx_mimo_constraints_car_path_planning(A,B,C,N,M,mu,rho);


% ymin = ylim(:,1);
% ymax = ylim(:,2);
% 
% dumin = dulim(:,1);
% dumax = dulim(:,2);

len_const = q + n + q + p;
len_horizon = q * N + n + q + p;
if numel(inputs) == len_horizon
    yref_full = inputs(1:q*N);
    if isequal(size(yref_full), [q*N, 1])
        yref_full = reshape(yref_full, q, N);
    end
    if ~isequal(size(yref_full), [q, N])
        error('mpc_ss_dx_mimo_constraints_car_path_planning: invalid yref horizon size [%s].', mat2str(size(yref_full)));
    end
    Yref = reshape(yref_full, q*N, 1);
    offset = q*N;
elseif numel(inputs) == len_const
    yref = inputs(1:q);
    Yref = repmat(yref, N, 1);
    offset = q;
else
    error('mpc_ss_dx_mimo_constraints_car_path_planning: invalid input length [%d]. Expected %d or %d.', numel(inputs), len_const, len_horizon);
end

dxk = inputs(offset+1:offset+n);  % dx(k)
yk = inputs(offset+n+1:offset+n+q); % y(k)
uk1 = inputs(offset+n+q+1:offset+n+q+p); %u(k-1)

xik = [dxk;yk]; % Augmented state xi(k)

v_x_e = yk(2);  % Longitudinal velocity of the Ego vehicle

% % Free response
F = Phi_p*xik;
F_x = Phi_x*xik;     
F_y = Phi_y*xik;

% Adaptation of the control constraints:
column = eye(2);

Uk1 = uk1;
for i=2:M
    column = [column; eye(2)];
    Uk1 = [Uk1; uk1];
end  

% Obstacle bounding rectangles (case v_x_v = 0; obstacle vehicle is static)

n_obs = length(obstacles);

% CORRIGIDO: b_ineq_2 agora tem 4*N*n_obs linhas, na mesma ordem de blocos
% usada para montar S_ineq em matrices_ss_dx_mimo_constraints_car_path_
% planning ([-G_x; G_x; -G_y; G_y], repetido por obstaculo)
b_ineq_2 = zeros(4*N*n_obs, 1);

for k = 1:n_obs
    obs = obstacles(k);
    P_x = obs.P_x;
    P_y = obs.P_y;
    L = obs.L .* ones(N,1);      % one value, or one per step
    W = obs.W .* ones(N,1);

    v_rel = v_x_e - obs.V_x; % relative velocity between ego and obstacle

    l_safe_1 = L;                % safety margin
    %l_safe_2 = L + v_rel*C_1;  % safety margin in dependancy of the speed
    l_safe_2 = L;                % safety margin

    base = 4*N*(k-1);

    % Right side of the obstacle avoidance constraints
    b_ineq_2(base+1:base+4*N, :)  = [F_x - P_x - l_safe_2
                              - F_x + P_x - l_safe_2
                              F_y - P_y - W
                              - F_y + P_y - W];
    % disp(b_ineq{:});

end

sum_constraints = repmat(3,N*n_obs,1);

% NOVO: restricoes de limite de via (mesma ordem de blocos de Lane_aux =
% [-G_y; G_y] na funcao de matrizes)
b_lane = [F_y - y_road_min ; y_road_max - F_y];

                      
% Optimal control calculation
%==========================================================================
% Right side of the constraints 

bqp = [Umax-Uk1;Uk1-Umin; b_ineq_2; sum_constraints; b_lane];
%==========================================================================
% Linear term of the cost function formulation

fqp = 2*Gn'*(F - Yref);

%CPLEX Solution (Mixed-Integer Quadratic programming)
%==========================================================================

Amiqp = Aqp;

bmiqp = bqp;

fmiqp = [fqp;zeros(Ndec,1)];

Hmiqp = [Hqp zeros(NvarU,Ndec);zeros(Ndec,NvarU) zeros(Ndec,Ndec)];

Hmiqp = (Hmiqp+Hmiqp')/2;
 
vartype = [[repmat('C',NvarU,1)];[repmat('B',Ndec,1)]];  

% valores numéricos (DM) - usados só na hora de resolver
% Hd = py.casadi.DM(Hmiqp);
% Ad = py.casadi.DM(Amiqp);
% fd = py.casadi.DM(fmiqp);
% bd = py.casadi.DM(bmiqp);

% % qp struct na CRIAÇÃO do solver: precisa de SPARSITY, não dos valores
% qp = struct;
% qp.h = Hd.sparsity();
% qp.a = Ad.sparsity();

% % vetor discrete: 0 = contínua, 1 = binária/inteira
% discrete = double(vartype == 'B');
% opts = struct;
% opts.discrete = py.list(int32(discrete));   % precisa ser lista de int, não array de double

% S = py.casadi.conic('S', 'cplex', qp, opts);

% % agora sim, os valores numéricos entram na chamada de resolução
% sol = S(pyargs('h', Hd, 'g', fd, 'a', Ad, 'uba', bd));
% sol = sol{'x'};  % solution vector (DM)
% DUk = full(double(sol{'x'}));

opts = cplexoptimset('cplex');
opts.threads = 1;
opts.diagnostics = 'on';
opts.presolve = 1;
[DUk, diag] = cplexmiqp(Hmiqp,fmiqp,Amiqp,bmiqp,[],[],[],[],[],[],[],vartype',[],opts);

% n = size(Hmiqp, 2);   % número de variáveis de decisão

% model.Q     = 0.5 * sparse((Hmiqp + Hmiqp')/2);  % garante simetria
% model.obj   = fmiqp;
% model.A     = sparse(Amiqp);
% model.rhs   = bmiqp;
% model.sense = repmat('<', size(Amiqp,1), 1);
% model.vtype = vartype';
% model.lb    = -inf(n,1);     % <-- ESSENCIAL: permite valores negativos
% model.ub    =  inf(n,1);
% model.modelsense = 'min';

% % params.Threads    = 1;
% % params.OutputFlag = 1;
% % params.Presolve   = 1;

% result = gurobi(model, params);

% DUk  = result.x;
% diag = result;

% % Check if the regular solution is empty but a solution pool exists
% if isempty(DUk) && isfield(output, 'cplexstatus')
%     fprintf('Solver stopped with status: %d\n', output.cplexstatus);

%     % Check if CPLEX found at least one feasible point before stopping
%     if isfield(output, 'bestnode') && ~isempty(output.bestnode)
%         DUk = output.bestnode; 
%         fprintf('Extracted partial solution from the best node.\n');
%     else
%         fprintf('No feasible partial solution was found before failure.\n');
%     end
% end

% 
X = G*DUk(1:p*M) + F;   % generates the trajectory as solution 
%                           % of the optimization problem.
% X_out = X(q+1);
% Y_out = X(q+3);      
% V_out = X(q+2);

sys.duk = DUk(1:p);

sys.x = reshape(X,[],N);

sys.diag = diag;


b=cputime;  
c = b-a;
% sys =  [X(1:q);DUk(1:p);c;X_out;Y_out;V_out]; % Output of the S-function (trajectory and increment in the p controls)
end