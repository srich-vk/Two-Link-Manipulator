function output = pd_controller(~, s, m1, m2, l1, l2, g, kp1, kd1, kp2, kd2, q1_fin, q2_fin)
% PD Controller for Two-Link Manipulator
% State vector: [q1, q2, q1dot, q2dot]

    %% Extract State Variables
    q1     = s(1);
    q2     = s(2);
    q1dot  = s(3);
    q2dot  = s(4);

    %% Errors
    e1 = q1_fin - q1;
    e2 = q2_fin - q2;

    %% PD Control Forces
    f1 = kp1 * e1 - kd1 * q1dot;
    f2 = kp2 * e2 - kd2 * q2dot;

    %% Inertia (Mass) Matrix
    M11 = (m1 + m2) * (l1^2) + m2 * l2 * (l2 + 2 * l1 * cos(q2));
    M22 = m2 * (l2^2);
    M12 = m2 * l2 * (l2 + l1 * cos(q2));
    M21 = M12;
    M   = [M11, M12;
           M21, M22];

    %% Coriolis & Centrifugal Matrix
    c11 = -m2 * l1 * l2 * sin(q2) * q1dot;
    c12 = -m2 * l1 * l2 * sin(q2) * (q1dot + q2dot);
    c21 = 0;
    c22 = m2 * l1 * l2 * sin(q2) * q2dot;
    C   = [c11, c12;
           c21, c22];

    %% Gravitational Matrix
    G1 = m1 * l1 * g * cos(q1) + m2 * g * (l2 * cos(q1 + q2) + l1 * cos(q1));
    G2 = m2 * l2 * g * cos(q1 + q2);
    G  = [G1; G2];

    %% Control Force Vector
    f = [f1; f2];

    %% Compute Accelerations
    q_dot_vec   = [q1dot; q2dot];
    q_ddot_vec  = inv(M) * (-C * q_dot_vec - G) + f;

    ddq1 = q_ddot_vec(1);
    ddq2 = q_ddot_vec(2);

    %% Output Derivatives
    output = [q1dot;
              q2dot;
              ddq1;
              ddq2];
end
