classdef Mav
    properties
        % Physical parameters
        m % mass
        l % arm
        J % inertial moment
        g % gravity acceleration
        h % integration step

        % Rotor forces
        f1 % force in the rotor 1
        f2 % force in the rotor 2

        % Total force and torque
        f % force
        tau % torque

        % State variables
        r % position
        r_dot % velocity
        theta % attitude
        theta_dot % angular velocity
    end

    methods
        %% Constructor
        function obj = Mav(drone)
            %Initialization
            obj.m = drone.m;
            obj.l = drone.l;
            obj.J = drone.J;
            obj.g = drone.g;
            obj.h = drone.h;

            obj.f1 = drone.f1;
            obj.f2 = drone.f2;
           
            obj.r = drone.r;
            obj.r_dot = drone.r_dot;
            obj.theta = drone.theta;
            obj.theta_dot = drone.theta_dot;
            
            %Pre-computation
            obj.f = obj.f1 + obj.f2;
            obj.tau = obj.l * (obj.f1 - obj.f2);
        end
        
        %Updating the actuator inputs
        function obj = set_inputs(obj, f1, f2)
            obj.f1 = f1;
            obj.f2 = f2;

            obj.f = obj.f1 + obj.f2;
            obj.tau = obj.l * (obj.f1 - obj.f2);
        end

        %% Dynamical Modeling
        function obj = translation(obj)
           X = [obj.r; obj.r_dot];   % [x; y; x_dot; y_dot]

            fn = @(X) [ ...
                X(3); ...
                X(4); ...
                -(obj.f/obj.m) * sin(obj.theta); ...
                (obj.f/obj.m) * cos(obj.theta) - obj.g ...
            ];

            k1 = obj.h * fn(X);
            k2 = obj.h * fn(X + k1/2);
            k3 = obj.h * fn(X + k2/2);
            k4 = obj.h * fn(X + k3);

            X = X + k1/6 + k2/3 + k3/3 + k4/6;

            obj.r = X(1:2);
            obj.r_dot = X(3:4); 
        end

        function obj = rotation(obj)
           T = [obj.theta; obj.theta_dot];

            fn = @(T) [ ...
                T(2); ...
                obj.tau / obj.J ...
            ];

            k1 = obj.h * fn(T);
            k2 = obj.h * fn(T + k1/2);
            k3 = obj.h * fn(T + k2/2);
            k4 = obj.h * fn(T + k3);

            T = T + k1/6 + k2/3 + k3/3 + k4/6;

            obj.theta = T(1);
            obj.theta_dot = T(2); 
        end

        % Complete plant step
        function obj = step(obj, f1, f2)
            obj = obj.set_inputs(f1, f2);
            obj = obj.translation();
            obj = obj.rotation();
        end
            
    end

end

