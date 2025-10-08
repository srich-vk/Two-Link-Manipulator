%% System Parameters
m1 = 5;    % Mass of Link 1
m2 = 3;     % Mass of Link 2
l1 = 0.25;   % Length of Link 1
l2 = 0.15;   % Length of Link 2
g  = 9.81;  % Gravitational Acceleration

%% Initial Conditions
q10    = 0.2;
q20    = 0.15;
x10    = 0; 
x20    = 0;
q1dot0 = 0;
q2dot0 = 0;

t0 = 0;
tf = 10;

%% Desired Final Joint Angles
q1_fin = 0;
q2_fin = 0;

%% PI Controller Gains
kp1 = 200;  ki1 = 3;
kp2 = 300;  ki2 = 3;

%% Simulation Setup
tspan = [t0 tf];
IC    = [q10 q20 x10 x20 q1dot0 q2dot0];

options = odeset('RelTol', 1e-3, 'AbsTol', 1e-6);

%% Run Simulation
[time, state_values] = ode45(@(t,s) pi_controller(t, s, m1, m2, l1, l2, g, kp1, ki1, kp2, ki2, q1_fin, q2_fin), ...
                              tspan, IC, options);

%% Extract Joint Angles
q1 = state_values(:, 1);
q2 = state_values(:, 2);

%% Plot Joint Angles
figure;
subplot(2,1,1);
plot(time, q1, 'r', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('q1 (rad)');
title('Joint Angle q1 vs Time (PI Control)');
grid on;

subplot(2,1,2);
plot(time, q2, 'g', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('q2 (rad)');
title('Joint Angle q2 vs Time (PI Control)');
grid on;

sgtitle('Joint Angle Values vs Time (PI Control)');

%% Compute and Plot Errors
e1 = q1_fin - q1;
e2 = q2_fin - q2;

figure;
subplot(2,1,1);
plot(time, e1, 'r', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('e1 (rad)');
title('Error in q1 (PI Control)');
grid on;

subplot(2,1,2);
plot(time, e2, 'g', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('e2 (rad)');
title('Error in q2 (PI Control)');
grid on;

sgtitle('Joint Angle Errors vs Time (PI Control)');
