classdef YALMIP_MPC < LinearMPC
    properties
        obs; C_1
        b; r_o_x; r_o_y; L_o; W_o
    end

    methods
        function self = YALMIP_MPC(obs, C_1, Ad1, Bd1, Cd1, Dd1, N, M, Q_miqp, R_miqp, solver)
            if nargin < 11 || isempty(solver)
                solver = 'cplex';
            end
            self@LinearMPC(Ad1, Bd1, Cd1, Dd1, N, M, Q_miqp, R_miqp, solver);
            self.obs = obs;
            self.C_1 = C_1;

            self.setup();
            self.build_optimizer();
        end

        function setup(self)
            setup@LinearMPC(self);

            self.b = binvar(4, self.N);

            self.r_o_x = sdpvar(1);
            self.r_o_y = sdpvar(1);
            self.L_o   = sdpvar(1);
            self.W_o   = sdpvar(1);

            M_big = 1e5;
            for k = 1:self.N
                v = self.y_init(2);
                self.add_constraints([
                    self.y(1, k) <= self.r_o_x - (self.L_o + 0.5*v) + M_big*self.b(1, k), ...
                    self.y(1, k) >= self.r_o_x + (self.L_o + 0.5*v) - M_big*self.b(2, k), ...
                    self.y(3, k) <= self.r_o_y - self.W_o + M_big*self.b(3, k), ...
                    self.y(3, k) >= self.r_o_y + self.W_o - M_big*self.b(4, k), ...
                    sum(self.b(:, k)) <= 3]);
            end

            for k = 1:self.M
                self.add_constraints(-15 <= self.du(1, k) <= 15);
                self.add_constraints(-1  <= self.du(2, k) <= 1);
            end
        end

        function build_optimizer(self)
            inputs  = {self.dx_init, self.y_init, self.yref, ...
                       self.Ad_p, self.Bd_p, self.Cd_p, ...
                       self.r_o_x, self.r_o_y, self.L_o, self.W_o};
            outputs = {self.du, self.y, self.dx, self.b};
            options = sdpsettings('solver', self.solver, 'verbose', 0);
            self.opt = optimizer(self.constraints, self.objective, ...
                options, inputs, outputs);
        end

        function [Uk, x_pred, sol] = solve(self, yref, Xk)
            p = size(self.Bd, 2);

            yk  = self.Cd * Xk;
            Xk_next_hat = self.Ad * Xk + self.Bd * self.last_Uk;
            DXk = Xk_next_hat - Xk;

            xr = yref(:, 1);

            obs = self.obs(1);
            r_o_x = obs.P_x(1);
            r_o_y = obs.P_y(1);
            L_o = obs.L(1);
            W_o = obs.W(1);

            inputs = {DXk, yk, xr, self.Ad, self.Bd, self.Cd, ...
                      r_o_x, r_o_y, L_o, W_o};
            [solutions, err] = self.opt{inputs};

            if err ~= 0
                sol.failed = true;
                sol.duk = zeros(p, 1);
                sol.x = [];
                sol.diag = err;
                Uk = self.last_Uk;
                x_pred = [];
                return;
            end

            du = solutions{1};
            y_pred = solutions{2};

            self.last_Uk = self.last_Uk + du(:, 1);
            Uk = self.last_Uk;
            x_pred = y_pred(:, 2:end);

            sol.failed = false;
            sol.duk = du(:, 1);
            sol.x = x_pred;
            sol.diag = err;
        end

        function update_obstacles(self, obs)
            self.obs = obs;
        end
    end
end