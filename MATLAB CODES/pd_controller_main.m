%% System Parameters
m1 = 5;    % Mass of Link 1
m2 = 3;     % Mass of Link 2
l1 = 0.25;   % Length of Link 1
l2 = 0.15;   % Length of Link 2
g  = 9.81;  % Gravitational Acceleration

%% Initial Conditions
q10    = 0.2;
q20    = 0.15;
q1dot0 = 0;
q2dot0 = 0;

t0 = 0;
tf = 10;

%% Desired Final Joint Angles
q1_fin = 0;
q2_fin = 0;

%% PD Controller Gains
kp1 = 200;  kd1 = 200;
kp2 = 300;  kd2 = 300;

%% Simulation Setup
tspan = [t0 tf];
IC    = [q10 q20 q1dot0 q2dot0];

options = odeset('RelTol', 1e-3, 'AbsTol', 1e-6);

%% Run Simulation
[time, state_values] = ode45(@(t,s) pd_controller(t, s, m1, m2, l1, l2, g, kp1, kd1, kp2, kd2, q1_fin, q2_fin), tspan, IC, options);

%% Extract Joint Angles
q1 = state_values(:, 1);
q2 = state_values(:, 2);

%% Plot Joint Angles
figure;
subplot(2,1,1);
plot(time, q1, 'r', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('q1 (rad)');
title('Joint Angle q1 vs Time (PD Control)');
grid on;

subplot(2,1,2);
plot(time, q2, 'g', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('q2 (rad)');
title('Joint Angle q2 vs Time (PD Control)');
grid on;

sgtitle('Joint Angle Values vs Time (PD Control)');

%% Compute and Plot Errors
e1 = q1_fin - q1;
e2 = q2_fin - q2;

figure;
subplot(2,1,1);
plot(time, e1, 'r', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('e1 (rad)');
title('Error in q1 (PD Control)');
grid on;

subplot(2,1,2);
plot(time, e2, 'g', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('e2 (rad)');
title('Error in q2 (PD Control)');
grid on;

sgtitle('Joint Angle Errors vs Time (PD Control)');
