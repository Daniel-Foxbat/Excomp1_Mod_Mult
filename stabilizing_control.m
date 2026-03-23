classdef stabilizing_control
    properties
        % Physical parameters
        m
        l
        J
        g

        % Limits
        f_min
        f_max
        theta_max
        tau_min
        tau_max

        % Gains
        K1
        K2
        K3
        K4

        % Unit vectors
        e1
        e2

        % Allocation matrix
        G    
    end

    methods
        %Constructor
        function obj = stabilizing_control(sctr)
            obj.m = sctr.m;
            obj.l = sctr.l;
            obj.J = sctr.J;
            obj.g = sctr.g;

            obj.f_min = sctr.f_min;
            obj.f_max = sctr.f_max;
            obj.theta_max = sctr.theta_max;

            obj.K1 = sctr.K1;
            obj.K2 = sctr.K2;
            obj.K3 = sctr.K3;
            obj.K4 = sctr.K4;

            obj.e1 = [1; 0];
            obj.e2 = [0; 1];

            %obj.G = [1/2 1/(2*obj.l); 1/2 -1/(2*obj.l)];
            obj.G = [1 1; obj.l -obj.l];

            obj.tau_max = (obj.f_max - obj.f_min) * obj.l;
            obj.tau_min = -obj.tau_max;
        end

        function [f, theta_bar] = position_controller(obj, r_bar, r, r_dot)
            Fd = obj.m * obj.K3 * (r_bar - r) ...
               - obj.m * obj.K4 * r_dot ...
               + obj.m * obj.g * obj.e2;

            % Total thrust magnitude
            f = norm(Fd);

            % Saturation in thrust
            f = min(max(f, obj.f_min), obj.f_max);

            % Desired angle from force direction
            theta_bar = atan2(-Fd(1), Fd(2));
            %theta_bar = atan2(Fd(1), Fd(2));

            % Saturation in desired angle
            theta_bar = min(max(theta_bar, -obj.theta_max), obj.theta_max);
        end

        function tau = attitude_control(obj, theta_bar, theta, theta_dot)
            tau = obj.J * obj.K1 * (theta_bar - theta) ...
                - obj.J * obj.K2 * theta_dot;

            tau = min(max(tau, obj.tau_min), obj.tau_max);
        end

        function [f1, f2] = control_allocation(obj, f, tau)
            u = obj.G \ [f; tau];

            f1 = u(1);
            f2 = u(2);

            % Rotor saturation
            %f1 = min(max(f1, obj.f_min), obj.f_max);
            %f2 = min(max(f2, obj.f_min), obj.f_max);
        end

        % Full controller
        function [f1, f2, f, tau, theta_bar] = step(obj, r_bar, r, r_dot, theta, theta_dot)
            [f, theta_bar] = obj.position_controller(r_bar, r, r_dot);
            tau = obj.attitude_control(theta_bar, theta, theta_dot);
            [f1, f2] = obj.control_allocation(f, tau);
        end
    end
end
   