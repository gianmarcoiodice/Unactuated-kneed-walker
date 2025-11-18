function dxdt = state_3Dof(t, x)
global m_s m_t m_H a_s b_s a_t b_t l_s l_t L g


q1 = x(1);      
q1_dot = x(2);   
q2 = x(3);      
q2_dot = x(4);  
q3 = x(5);       
q3_dot = x(6);   

% Mass matrix elements
H11 = L^2*m_H + L^2*m_s + L^2*m_t + a_s^2*m_s + a_t^2*m_t + l_s^2*m_t + 2*a_t*l_s*m_t;
H12 = -L*cos(q1 - q2)*(b_t*m_t + l_t*m_s);
H13 = -L*b_s*m_s*cos(q1 - q3);
H22 = m_t*b_t^2 + m_s*l_t^2;
H23 = b_s*l_t*m_s*cos(q2 - q3);
H33 = b_s^2*m_s;

% Assemble mass matrix H
H = [H11, H12, H13;
     H12, H22, H23;
     H13, H23, H33];

% Coriolis and centrifugal terms matrix B multiplied by velocity vector
B = [0, -L*q2_dot*sin(q1 - q2)*(b_t*m_t + l_t*m_s), -L*b_s*m_s*q3_dot*sin(q1 - q3);
     L*q1_dot*sin(q1 - q2)*(b_t*m_t + l_t*m_s), 0, b_s*l_t*m_s*q3_dot*sin(q2 - q3);
     L*b_s*m_s*q1_dot*sin(q1 - q3), -b_s*l_t*m_s*q2_dot*sin(q2 - q3), 0];


% Gravity vector G
G = [-g*sin(q1)*(L*m_H + L*m_s + L*m_t + a_s*m_s + a_t*m_t + l_s*m_t);
     g*sin(q2)*(b_t*m_t + l_t*m_s);
     b_s*g*m_s*sin(q3)];

% Compute accelerations (q double dot)
q_ddot = H \ (- B * [q1_dot; q2_dot; q3_dot] - G);   

% Compose state derivative vector
dxdt = [q1_dot; q_ddot(1); q2_dot; q_ddot(2); q3_dot; q_ddot(3)];


