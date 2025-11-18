function dxdt = state_2Dof(t, x)
global m_s m_t m_H a_s b_s a_t b_t l_s l_t L g

q1 = x(1);      
q1_dot = x(2);  
q2 = x(3);      
q2_dot = x(4);  

% Mass matrix elements
H11 = L^2*m_H + L^2*m_s + L^2*m_t + a_s^2*m_s + a_t^2*m_t + l_s^2*m_t + 2*a_t*l_s*m_t;
H12 = -L*cos(q1 - q2)*(b_s*m_s + b_t*m_t + l_t*m_s);
H22 = m_s*b_s^2 + 2*m_s*b_s*l_t + m_t*b_t^2 + m_s*l_t^2;

% Assemble mass matrix H
H = [H11, H12;
     H12, H22];

% Coriolis and centrifugal terms matrix B multiplied by velocity vector
B = [0, -L*q2_dot*sin(q1 - q2)*(b_s*m_s + b_t*m_t + l_t*m_s);
     L*q1_dot*sin(q1 - q2)*(b_s*m_s + b_t*m_t + l_t*m_s), 0];


% Gravity vector G
G = [-g*sin(q1)*(L*m_H + L*m_s + L*m_t + a_s*m_s + a_t*m_t + l_s*m_t);
     g*sin(q2)*(b_s*m_s + b_t*m_t + l_t*m_s)];

% Compute accelerations (q double dot)
q_ddot = H \ (-B * [q1_dot; q2_dot] - G); 

% Compose state derivative vector
dxdt = [q1_dot; q_ddot(1); q2_dot; q_ddot(2)];

