function thdot_plus = Heeljump(x)

global m_s m_t m_H a_s b_s a_t b_t l_s l_t L

% Angolo relativo tra stance e swing leg
alpha = x(end,1) - x(end,3);

% Estrazione delle velocità prima dell'impatto
q1_dot = x(end,2);   % stance leg
q2_dot = x(end,4);   % swing leg

% ----- Matrice Q+ (dopo heelstrike) -----
Q11p = (m_H + m_s + m_t)*L^2 + m_s*a_s^2 + m_t*(a_t + l_s)^2 ...
       - (m_s*(b_s + l_t) + m_t*b_t)*L*cos(alpha);

Q12p = m_s*(b_s + l_t)^2 + m_t*b_t^2 ...
       - (m_s*(b_s + l_t) + m_t*b_t)*L*cos(alpha);

Q21p = - (m_s*(b_s + l_t) + m_t*b_t)*L*cos(alpha);

Q22p = m_s*(b_s + l_t)^2 + m_t*b_t^2;

Q_plus = [Q11p, Q12p;
          Q21p, Q22p];

% ----- Matrice Q- (prima di heelstrike) -----
Q11m = (m_H*L + 2*m_t*(a_t + l_s) + 2*m_s*a_s)*L*cos(alpha) ...
       - m_s*a_s*(b_s + l_t) - m_t*b_t*(a_t + l_s);

Q12m = - m_s*a_s*(b_s + l_t) - m_t*b_t*(a_t + l_s);

Q21m = Q12m;

Q22m = 0;

Q_minus = [Q11m, Q12m;
           Q21m, Q22m];

% ----- Calcolo velocità dopo heelstrike -----
qdot_minus = [q1_dot; q2_dot];
qdot_plus = Q_plus \ (Q_minus * qdot_minus);

% Output: nuove velocità
thdot_plus = qdot_plus;
end
