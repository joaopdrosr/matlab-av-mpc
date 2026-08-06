
% %Sample Time
% 
T2 = 0.02;

% Matrix C
  
  C = [1 0 0 0 0 0;
       0 1 0 0 0 0;
       0 0 0 1 0 0];
             
% Matriz D
 
 D = zeros(3,2);    
 
% Discretization
%  
[Ad,Bd,Cd,Dd] = c2dm(Ac,Bc,C,D,T2,'zoh');

n_t = size(Ad,1);
p_t = size(Bd,2);
q_t = size(Cd,1);
  
  
   