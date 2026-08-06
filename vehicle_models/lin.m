function [A,B] = lin(Xe,Ue)
%car_dynamics = @(t, X,U) kinematic_dynamics(t,X,U);
n = size(Xe,1);
m = size(Ue,1);

% Matrix A

for  j = 1:n
    dxj = zeros(n,1);
    dxj(j) = 0.025*Xe(j) + eps;
    Xpup = car_dynamics(0,Xe+dxj,Ue);    
    Xpdw = car_dynamics(0,Xe-dxj,Ue);
    A(:,j) = (Xpup-Xpdw)/(2*dxj(j));
end

% Matrix B

for j = 1:m
    duj = zeros(m,1);
    duj(j) = 0.025*Ue(j) + eps;
    Upup = car_dynamics(0,Xe,(Ue+duj));     
    Updw = car_dynamics(0,Xe,(Ue-duj));    
    B(:,j) = (Upup-Updw)/(2*duj(j));
end


