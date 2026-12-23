classdef YALMIP_Tracker < LinearMPC
    properties
        umin; umax
        u_abs; u_init
    end

    methods
        function self = YALMIP_Tracker(Ac, Bc, Ad, Bd, Cd, Dd, N2, M2, Q, R, umin, umax, solver)
            if nargin < 13 || isempty(solver)
                solver = 'quadprog';
            end
            self@LinearMPC(Ad, Bd, Cd, Dd, N2, M2, Q, R, solver);
            self.umin = umin;
            self.umax = umax;

            self.setup();
            self.build_optimizer();
        end

        function setup(self)
            setup@LinearMPC(self);

            self.u_abs  = sdpvar(self.nu, self.M);
            self.u_init = sdpvar(self.nu, 1);

            self.add_constraints(self.u_abs(:, 1) == self.u_init + self.du(:, 1));
            for k = 2:self.M
                self.add_constraints(self.u_abs(:, k) == ...
                    self.u_abs(:, k-1) + self.du(:, k));
            end

            for k = 1:self.M
                self.add_constraints(self.umin <= self.u_abs(:, k));
                self.add_constraints(self.u_abs(:, k) <= self.umax);
            end
        end

        function build_optimizer(self)
            inputs  = {self.dx_init, self.y_init, self.yref, ...
                       self.Ad_p, self.Bd_p, self.Cd_p, self.u_init};
            outputs = {self.du, self.y, self.dx};
            options = sdpsettings('solver', self.solver, 'verbose', 0);
            self.opt = optimizer(self.constraints, self.objective, ...
                options, inputs, outputs);
        end

        function [Uk, duk] = solve(self, yref, Xk)
            yk  = self.Cd * Xk;
            DXk = self.last_DXk;

            inputs = {DXk, yk, yref(:, 1), self.Ad, self.Bd, self.Cd, self.last_Uk};
            [solutions, err] = self.opt{inputs};

            if err ~= 0
                Uk = self.last_Uk;
                duk = zeros(self.nu, 1);
                return;
            end

            du = solutions{1};

            self.last_Uk = self.last_Uk + du(:, 1);
            Uk = self.last_Uk;
            duk = du(:, 1);

            self.last_DXk = self.Ad * Xk + self.Bd * Uk - Xk;
        end
    end
end