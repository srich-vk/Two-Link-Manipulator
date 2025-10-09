clear; clc;

% init param
m1 = 5;           
m2 = 3;         
l1 = 0.25;      
l2 = 0.15;       
g = 9.81;      

% init condition
q1_init = 0.2;   
q2_init = 0.15;  
q1dot_init = 0;  
q2dot_init = 0;   

q_init = [q1_init; q2_init];
qdot_init = [q1dot_init; q2dot_init];

% desired config
q_desired = [0; 0];  

% sim param
t_end = 15;         
dt = 0.01;          

% control gain
% P
Kp1 = 10;
Kp2 = 6;

% I 
Ki1 = 2;
Ki2 = 1;

% D
Kd1 = 10;
Kd2 = 6;
