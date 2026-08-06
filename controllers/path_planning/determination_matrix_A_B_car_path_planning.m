T = 0.2;     % passo do controlador de alto nível [s]

% Modelo contínuo linear (modo simplificado para planejamento de caminho)
    A = [0, 1., 0, 0;
         0, 0, 0, 0;
         0, 0, 0, 1.;
         0, 0, 0, 0];
    B = [0, 0;
         1., 0;
         0, 0;
         0, 1.];
    C = diag([1., 1., 1., 1.]);
    D = zeros(4,2);

    % Discretiza o modelo para o passo T usando ZOH
    model = c2d(ss(A, B, C, D), T, 'zoh');
    Ad1 = model.a; Bd1 = model.b; Cd1 = model.c; Dd1 = model.d;

    % Dimensões do sistema
    n = size(A,1);    % estados
    p = size(B,2);    % controles
    q = size(C,1);    % saídas