classdef guidance
    properties
        Wj              % waypoints matrix [N x 2]
        current_wp      % current waypoint index
        tol             % distance tolerance
        Kg              % guidance gain
        r_bar           % desired position [2 x 1]
    end

    methods
        %% Constructor
        function obj = guidance(gd)
            obj.Wj = gd.Wj;
            obj.current_wp = gd.current_wp;
            obj.tol = gd.tol;
            obj.Kg = gd.Kg;
            obj.r_bar = gd.r_bar;
        end

        %% Compute desired position
        function [obj, r_bar] = compute_reference(obj, r)
            % Current waypoint
            wp = obj.Wj(obj.current_wp, :)';

            % If current waypoint is reached, go to the next one
            if norm(wp - r) < obj.tol
                if obj.current_wp < size(obj.Wj, 1)
                    obj.current_wp = obj.current_wp + 1;
                end
                wp = obj.Wj(obj.current_wp, :)';
            end

            % Guidance law
            if norm(wp - r) < obj.tol
                obj.r_bar = wp;
            else
                obj.r_bar = r + obj.Kg * (wp - r);
            end

            r_bar = obj.r_bar;
        end
    end
end