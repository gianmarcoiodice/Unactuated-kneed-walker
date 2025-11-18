function thdot_plus = Kneejump(x)

global m_s m_t m_H a_s b_s a_t b_t l_s l_t L

% Angoli articolari
q1 = x(end, 1);   
q1_dot = x(end, 2);
q2 = x(end, 3);  
q2_dot = x(end, 4);
q3 = x(end, 5);   
q3_dot = x(end, 6);
% Angoli relativi
alpha = q1 - q2;
beta  = q1 - q3;
gamma = q2 - q3;

% Matrice Q+ (dopo l'impatto, ginocchio bloccato: 2 DOF)
% Q+ elements (after kneestrike, 2 DOF)
Q11p = (m_H + m_s + m_t)*L^2 + m_s*a_s^2 + m_t*(a_t + l_s)^2 ...
       - (m_s*(b_s + l_t) + m_t*b_t)*L*cos(alpha);

Q12p = m_s*(b_s + l_t)^2 + m_t*b_t^2 ...
       - (m_s*(b_s + l_t) + m_t*b_t)*L*cos(alpha);

Q21p = - (m_s*(b_s + l_t) + m_t*b_t)*L*cos(alpha);

Q22p = m_s*(b_s + l_t)^2 + m_t*b_t^2;

% Assemble Q+ matrix
Q_plus = [
    Q11p, Q12p;
    Q21p, Q22p
];


% Matrice Q- (prima dell’impatto, ginocchio sbloccato: 3 DOF)

Q11m = (m_H + m_s + m_t)*L^2 + m_s*a_s^2 + m_t*(a_t + l_s)^2 ...
       - (m_t*b_t + m_s*l_t)*L*cos(alpha) - L*b_s*m_s*cos(beta);

Q12m = m_t*b_t^2 + m_s*l_t^2 ...
       - (m_t*b_t + m_s*l_t)*L*cos(alpha) + m_s*b_s*l_t*cos(gamma);

Q13m = m_s*b_s*(b_s - L*cos(beta) + l_t*cos(gamma));

Q21m = - (m_s*l_t + m_t*b_t)*L*cos(alpha) - m_s*L*b_s*cos(beta);

Q22m = m_t*b_t^2 + m_s*l_t^2 + m_s*b_s*l_t*cos(gamma);

Q23m = m_s*b_s*(b_s + l_t*cos(gamma));

% Assemble Q- matrix
Q_minus = [
    Q11m, Q12m, Q13m;
    Q21m, Q22m, Q23m
];


% Calcolo delle velocità angolari post-collisione
qdot_minus = [q1_dot; q2_dot; q3_dot];
qdot_plus = Q_plus \ (Q_minus * qdot_minus);

% Risultato: nuove velocità per q1 e q2 (q3 si blocca e = q2)
thdot_plus = [qdot_plus; qdot_plus(2)];   

end
