% Add to path
addpath('Mav');
addpath('stabilizing_control');
addpath('guidance');

% Clean
clc
clear
clear classes
close all


% Plot configuration
set(groot,'defaultFigureColor','w')
set(groot,'defaultAxesColor','w')
set(groot,'defaultAxesXColor','k')
set(groot,'defaultAxesYColor','k')
set(groot,'defaultAxesFontName','Times New Roman')
set(groot,'defaultAxesFontSize',12)
set(groot,'defaultAxesLineWidth',1.0)
set(groot,'defaultLineLineWidth',2.0)


% Simulation parameters
Tsim = 100;          % total simulation time [s]
h    = 0.01;        % integration step [s]
N    = round(Tsim/h);


% Environment
env.xmin = 0;
env.xmax = 4;
env.ymin = 0;
env.ymax = 3;

% Obstacles: [xmin ymin width height]
obstacles = [
    1.0  1.0  0.5  1.0;
    2.5  2.0  0.5  1.0
];

% Initial and final points
r0 = [0.5; 1.5];
rd = [3.5; 2.5];

% Manual waypoints [x y]
Wj = [0.5 1.5;
      0.8 2.4;
      2.0 2.4;
      2.0 1.5;
      3.5 1.5;
      3.5 2.5];

% Build guidance object
gd.Wj = Wj;
gd.current_wp = 1;
gd.tol = 0.10;
gd.Kg = 0.09;
gd.r_bar = Wj(1,:).';

oGuidance = guidance(gd);

% Build controller object
sctr.m = 1.0;
sctr.l = 0.25;
sctr.J = 0.01;
sctr.g = 9.81;

%sctr.f_min = 0.05*9.81;
%sctr.f_max = 9.81;

sctr.f_min = 0.0;
sctr.f_max = 20.0;

sctr.theta_max = 30*pi/180;

sctr.K1 = 75.30;
sctr.K2 = 11.98;
sctr.K3 = 3.80;
sctr.K4 = 2.30;

oCtrl = stabilizing_control(sctr);

% Build MAV object
drone.m = 1.0;
drone.l = 0.25;
drone.J = 0.01;
drone.g = 9.81;
drone.h = h;

drone.f1 = 0.0;
drone.f2 = 0.0;

drone.r = r0;
drone.r_dot = [0; 0];

drone.theta = 0.0;
drone.theta_dot = 0.0;

oMav = Mav(drone);

% History allocation
t_hist         = zeros(1,N);
r_hist         = zeros(2,N);
r_bar_hist     = zeros(2,N);
theta_hist     = zeros(1,N);
theta_bar_hist = zeros(1,N);
f_hist         = zeros(1,N);
tau_hist       = zeros(1,N);
f1_hist        = zeros(1,N);
f2_hist        = zeros(1,N);
wp_index_hist  = zeros(1,N);

% Main loop
for k = 1:N
    t = (k-1)*h;

    % Guidance
    [oGuidance, r_bar] = oGuidance.compute_reference(oMav.r);

    % Position controller
    [f, theta_bar] = oCtrl.position_controller(r_bar, oMav.r, oMav.r_dot);

    % Attitude controller
    tau = oCtrl.attitude_control(theta_bar, oMav.theta, oMav.theta_dot);

    % Control allocation
    [f1, f2] = oCtrl.control_allocation(f, tau);

    % MAV dynamics
    oMav = oMav.step(f1, f2);
    
    % Save history
    t_hist(k)         = t;
    r_hist(:,k)       = oMav.r;
    r_bar_hist(:,k)   = r_bar;
    theta_hist(k)     = oMav.theta;
    theta_bar_hist(k) = theta_bar;
    f_hist(k)         = f;
    tau_hist(k)       = tau;
    f1_hist(k)        = f1;
    f2_hist(k)        = f2;
    wp_index_hist(k)  = oGuidance.current_wp;
end

figure
plot(r_hist(1,:), 'b', 'LineWidth', 2.5)
hold on
plot(r_hist(2,:), 'g', 'LineWidth', 2.5)
grid on
xlabel('k')
ylabel('state')
legend('x','y')
title('Histórico bruto de x e y')

%{
figure
plot(1:size(r_hist,2), r_hist(1,:), 'b')
hold on
plot(1:size(r_hist,2), r_hist(2,:), 'g')
grid on
xlabel('k')
ylabel('state')
legend('x','y')
title('Histórico bruto de x e y')
%}

set(groot,'defaultFigureColor','w')
set(groot,'defaultAxesColor','w')
set(groot,'defaultAxesXColor','k')
set(groot,'defaultAxesYColor','k')

figure('Color','w')
hold on
grid on
box on
axis equal

% Environment border
rectangle('Position', [env.xmin env.ymin env.xmax-env.xmin env.ymax-env.ymin], ...
          'EdgeColor', 'k', 'LineWidth', 2)

% Obstacles
for i = 1:size(obstacles,1)
    rectangle('Position', obstacles(i,:), ...
              'FaceColor', [0.8 0.8 0.8], ...
              'EdgeColor', 'k')
end

% Initial and final points
plot(r0(1), r0(2), 'go', 'LineWidth', 2.5)
plot(rd(1), rd(2), 'ro', 'LineWidth', 2.5)

% Waypoints
plot(Wj(:,1), Wj(:,2), 'ko-', 'LineWidth', 2.5)

% MAV trajectory
plot(r_hist(1,:), r_hist(2,:), 'b', 'LineWidth', 2.5)

% Guidance reference trajectory
plot(r_bar_hist(1,:), r_bar_hist(2,:), 'r', 'LineWidth', 2.0)

xlabel('x')
ylabel('y')
title('2D trajectory in rectangular environment')
legend('Origin', 'Destination', 'Waypoints', 'MAV trajectory', 'r\_bar')



%{
rectangle('Position', [env.xmin env.ymin env.xmax-env.xmin env.ymax-env.ymin], ...
          'EdgeColor', 'k', 'LineWidth', 1.8)

for i = 1:size(obstacles,1)
    rectangle('Position', obstacles(i,:), ...
              'FaceColor', [0.85 0.85 0.85], ...
              'EdgeColor', [0.3 0.3 0.3], ...
              'LineWidth', 1.0)
end

plot(r0(1), r0(2), 'o', ...
    'Color', [0 0.5 0], ...
    'MarkerSize', 7, ...
    'LineWidth', 2)

plot(rd(1), rd(2), 'o', ...
    'Color', [0.85 0 0], ...
    'MarkerSize', 7, ...
    'LineWidth', 2)

plot(Wj(:,1), Wj(:,2), 'k-', ...
    'LineWidth', 1.5, ...
    'Marker', 'o', ...
    'MarkerSize', 6)

plot(r_hist(1,:), r_hist(2,:), '-', ...
    'Color', [0 0.2 0.9], ...
    'LineWidth', 2.5)

xlabel('x [m]')
ylabel('y [m]')
title('2D trajectory in rectangular environment')
legend('Origin', 'Destination', 'Waypoints', 'MAV trajectory', ...
       'Location', 'best')

%}

figure('Color','w')
plot(t_hist, theta_hist, 'b', 'LineWidth', 2.2)
hold on
plot(t_hist, theta_bar_hist, 'r', 'LineWidth', 2.2)
grid on
box on
xlabel('Time [s]')
ylabel('\theta [rad]')
title('Attitude response')
legend('\theta', '\theta_{ref}', 'Location', 'best')

% Plot: control signals
figure
plot(t_hist, f_hist, 'LineWidth', 2.5)
grid on
xlabel('time [s]')
ylabel('f')
title('Total thrust')

figure
plot(t_hist, tau_hist, 'LineWidth', 2.5)
grid on
xlabel('time [s]')
ylabel('\tau')
title('Torque')

% Plot: rotor forces
figure
plot(t_hist, f1_hist, 'LineWidth', 2.5)
hold on
plot(t_hist, f2_hist, 'LineWidth', 2.5)
grid on
xlabel('time [s]')
ylabel('rotor forces')
title('Rotor forces')
legend('f1', 'f2')

figure
subplot(2,1,1)
plot(t_hist, r_hist(1,:), 'b-', 'LineWidth', 1.5)
hold on
plot(t_hist, r_bar_hist(1,:), 'r-', 'LineWidth', 1.5)
grid on
legend('x','x_{bar}')
ylabel('x')

subplot(2,1,2)
plot(t_hist, r_hist(2,:), 'b-', 'LineWidth', 1.5)
hold on
plot(t_hist, r_bar_hist(2,:), 'r-', 'LineWidth', 1.5)
grid on
legend('y','y_{bar}')
ylabel('y')
xlabel('t')

figure('Color','w')

subplot(2,1,1)
plot(t_hist, r_hist(1,:), 'b', 'LineWidth', 2.5)
hold on
plot(t_hist, r_bar_hist(1,:), 'r', 'LineWidth', 2.5)
grid on
box on
ylabel('x [m]')
legend('x', 'x_{ref}', 'Location','best')
title('Position tracking')

subplot(2,1,2)
plot(t_hist, r_hist(2,:), 'b', 'LineWidth', 2.5)
hold on
plot(t_hist, r_bar_hist(2,:), 'r', 'LineWidth', 2.5)
grid on
box on
ylabel('y [m]')
xlabel('Time [s]')
legend('y', 'y_{ref}', 'Location','best')



