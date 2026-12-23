classdef LinearMPC < handle
    properties
        N; M
        Ad; Bd; Cd; Dd
        Q; R
        nx; nu; q

        dx; du; y
        dx_init; y_init; yref
        Ad_p; Bd_p; Cd_p

        constraints; objective
        opt
        solver

        last_Uk; last_DXk
    end

    methods
        function self = LinearMPC(Ad, Bd, Cd, Dd, N, M, Q, R, solver)
            if nargin < 9 || isempty(solver)
                solver = 'quadprog';
            end
            self.Ad = Ad; self.Bd = Bd; self.Cd = Cd; self.Dd = Dd;
            self.N = N; self.M = M;
            self.Q = diag(Q); self.R = diag(R);
            self.nx = size(Ad, 1);
            self.nu = size(Bd, 2);
            self.q  = size(Cd, 1);
            self.solver = solver;
            self.last_Uk  = zeros(self.nu, 1);
            self.last_DXk = zeros(self.nx, 1);

            self.dx = sdpvar(self.nx, self.N + 1);
            self.du = sdpvar(self.nu, self.M);
            self.y  = sdpvar(self.q,  self.N + 1);

            self.dx_init = sdpvar(self.nx, 1);
            self.y_init  = sdpvar(self.q,  1);
            self.yref    = sdpvar(self.q,  1);
            self.Ad_p    = sdpvar(self.nx, self.nx, 'full');
            self.Bd_p    = sdpvar(self.nx, self.nu, 'full');
            self.Cd_p    = sdpvar(self.q,  self.nx, 'full');

            self.constraints = [];
            self.objective   = 0;
        end

        function setup(self)
            self.add_constraints(self.dx(:, 1) == self.dx_init);
            self.add_constraints(self.y(:, 1)  == self.y_init);

            for k = 1:self.N
                if k <= self.M
                    self.add_constraints(self.dx(:, k+1) == ...
                        self.Ad_p * self.dx(:, k) + self.Bd_p * self.du(:, k));
                else
                    self.add_constraints(self.dx(:, k+1) == ...
                        self.Ad_p * self.dx(:, k) + self.Bd_p * self.du(:, self.M));
                end
                self.add_constraints(self.y(:, k+1) == ...
                    self.y(:, k) + self.Cd_p * self.dx(:, k+1));

                self.add_cost((self.y(:, k+1) - self.yref)' * ...
                    self.Q * (self.y(:, k+1) - self.yref));
            end

            for k = 1:self.M
                self.add_cost(self.du(:, k)' * self.R * self.du(:, k));
            end
        end

        function add_constraints(self, new_constraints)
            self.constraints = [self.constraints, new_constraints];
        end

        function add_cost(self, new_cost)
            self.objective = self.objective + new_cost;
        end

        function build_optimizer(self)
            inputs  = {self.dx_init, self.y_init, self.yref, ...
                       self.Ad_p, self.Bd_p, self.Cd_p};
            outputs = {self.du, self.y, self.dx};
            options = sdpsettings('solver', self.solver, 'verbose', 0);
            self.opt = optimizer(self.constraints, self.objective, ...
                options, inputs, outputs);
        end

        function [Uk, duk, x_pred] = solve(self, yref, Xk)
            yk  = self.Cd * Xk;
            DXk = self.last_DXk;

            inputs = {DXk, yk, yref, self.Ad, self.Bd, self.Cd};
            [solutions, err] = self.opt{inputs};

            if err ~= 0
                Uk = self.last_Uk;
                duk = zeros(self.nu, 1);
                x_pred = [];
                return;
            end

            du = solutions{1};
            y_pred = solutions{2};

            self.last_Uk = self.last_Uk + du(:, 1);
            Uk = self.last_Uk;
            duk = du(:, 1);
            x_pred = y_pred(:, 2:end);

            self.last_DXk = self.Ad * Xk + self.Bd * Uk - Xk;
        end

        function set_model(self, Ad, Bd)
            self.Ad = Ad;
            self.Bd = Bd;
        end

        function reset(self)
            self.last_Uk  = zeros(self.nu, 1);
            self.last_DXk = zeros(self.nx, 1);
        end
    end
end