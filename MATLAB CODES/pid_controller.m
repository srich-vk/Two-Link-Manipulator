function output = pid_controller(~, s, q1f, q2f, m1, m2, l1, l2, g, kp1, kp2, kd1, kd2, ki1, ki2);
% PID Controller for Two-Link Manipulator
% State vector: [x1, x2, q1, q2, q1dot, q2dot]

    %% Extract State Variables
    x1     = s(1);
    x2     = s(2);
    q1     = s(3);
    q2     = s(4);
    q1dot  = s(5);
    q2dot  = s(6);

    %% Error Derivatives
    x1dot = q1f - q1;
    x2dot = q2f - q2;

    %% PID Control Forces
    f1 = kp1 * x1dot - kd1 * q1dot + ki1 * x1;
    f2 = kp2 * x2dot - kd2 * q2dot + ki2 * x2;

    %% Inertia (Mass) Matrix
    M11 = (m1 + m2) * (l1^2) + m2 * l2 * (l2 + 2 * l1 * cos(q2));
    M22 = m2 * (l2^2);
    M12 = m2 * l2 * (l2 + l1 * cos(q2));
    M21 = M12;
    M = [M11, M12;
         M21, M22];

    %% Coriolis & Centrifugal Matrix
    c11 = -m2 * l1 * l2 * sin(q2) * q2dot;
    c12 = -m2 * l1 * l2 * sin(q2) * (q1dot + q2dot);
    c21 =  0;
    c22 =  m2 * l1 * l2 * sin(q2) * q2dot;
    C = [c11, c12;
         c21, c22];

    %% Gravitational Matrix
    G1 = m1 * l1 * g * cos(q1) + m2 * g * (l2 * cos(q1 + q2) + l1 * cos(q1));
    G2 = m2 * l2 * g * cos(q1 + q2);
    G = [G1; G2];

    %% Control Force Vector
    f = [f1; f2];
    
    %% Compute Accelerations
    q_dot_matrix      = [q1dot; q2dot];
    q_double_dot_mat  = (inv(M)) * (-C * q_dot_matrix - G) + f;

    q_dd_1 = q_double_dot_mat(1);
    q_dd_2 = q_double_dot_mat(2);

    %% Output Derivatives
    output = [x1dot;
              x2dot;
              q1dot;
              q2dot;
              q_dd_1;
              q_dd_2];
end
