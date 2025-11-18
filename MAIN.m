clear all; close all;clc
global m_s m_t m_H a_s a_t b_s b_t l_s l_t L g phi_init

% Condizione iniziale
x0 = [0.1877, -1.1014, -0.2884, -0.0399, -0.2884, -0.0399];
% 
% % Condizione iniziale (fixed point) da perturbare per fare analisi con Poincare Map
% x_star = [0.188185440024280, -1.109587438790662, -0.288985440024281, -0.057148734500898, -0.288985440024281, -0.057148734500898];  % 6x1 vector
% % Percentuale di perturbazione (±0.005%)
% percent = 0.00005;  
% % Generazione perturbazione casuale
% perturbation = (2 * rand(1,6) - 1) .* (percent .* abs(x_star));  % 1x6 vettore
% % Stato perturbato
% x0 = x_star + perturbation;  % 1x6 vettore perturbato

cycle = 45;                  % numero di cicli da simulare
phi_init = 0.0504;           % inclinazione piano (in radianti)

% Parametri geometrici 
a_s = 0.375;    b_s = 0.125;   
a_t = 0.175;    b_t = 0.325;    

% Lunghezze derivate
l_s = a_s + b_s;         % lunghezza totale shank
l_t = a_t + b_t;         % lunghezza totale thigh
L   = l_s + l_t;         % lunghezza gamba stance

% Masse 
m_H = 0.5;      % massa del bacino
m_t = 0.5;      % massa della coscia
m_s = 0.05;     % massa della gamba

% Gravità
g = 9.81;       % accelerazione gravitazionale [m/s^2]

% === ODE solver options for event detection ===
options1 = odeset('events', @event_kneestrike, 'reltol', 1e-6);  % for kneestrike 
options2 = odeset('events', @event_heelstrike, 'reltol', 1e-6);  % for heelstrike

% === Time settings ===
del_t = 0.001;          % Sampling time (1 ms)
tspan = 0:del_t:1;      % Simulation time for each phase
slope = phi_init/(pi/180); % Convert initial slope to degrees

% === Initialize storage variables ===
rx = []; xi0 = [0 0];
p_H = []; p_1f = []; p_2f = []; p_1c = []; p_2c = [];
p_1s = []; p_1t = []; p_2s = []; p_2t = []; t = [];
v_H = []; v_1s = []; v_1t = []; v_2s = []; v_2t = [];

%xi0 ultimo contatto al suolo, punto di pivot
cambia=0;
slope_vet=[];
vel_vet=[];
time_vet=0;

MODE=1
%0= inclinazione costante
%1= inclinazione che aumenta
%2= inclinazione che aumente e diminuisce 

for n0 = 1:cycle

     if MODE == 2
         if cambia==0 && slope<7.5
         phi_init=phi_init+0.0504*5/100;
         cambia=0;
         else
         cambia=1;
         phi_init=phi_init-0.0504*5/100;
         end
     end
     if MODE == 1
        phi_init=phi_init+0.0504*5/100;
     end
        slope = phi_init/(pi/180); 


     xp=[];t = []; xf(n0,:) = x0;  
     

    % ---- First phase: unlocked knee dynamics (3-link) ----
    %ode45(FUNZIONE,INTERVALLO TEMPI DI SIMULAZIONE, STATO INIZIALE , OPZIONI DI RISOLUZIONE)
    [t1, x1] = ode45(@state_3Dof, tspan, x0, options1); 
    thdot_plus1 = Kneejump(x1);  % apply kneestrike jump
    x0 = [x1(end,1) thdot_plus1(1) x1(end,3) thdot_plus1(2)];  % new initial state
    xp = [xp; x1(1:end-1,:)]; % collect data
    t = t1(1:end-1);  % collect data

    % Compute segment positions and velocities
    [xi0, p_H, p_1f, p_2f, p_1c, p_2c] =position1(n0, x1, t1, xi0, p_H, p_1f, p_2f, p_1c, p_2c);
    [v_H] = velocity(n0,x1,v_H);
    
    % ---- Second phase: locked knee dynamics (2-link) ----
    [t2, x2] = ode45(@state_2Dof, tspan, x0, options2);
    thdot_plus2 = Heeljump(x2);  % apply heelstrike jump
    x0 = [x2(end,3) thdot_plus2(1) x2(end,1) thdot_plus2(2) x2(end,1) thdot_plus2(2)];
    xp = [xp; x2(:,1) x2(:,2) x2(:,3) x2(:,4) x2(:,3) x2(:,4)];  % combine states
    t = [t; t2 + t1(end)];          % total time vector
    
    % Update positions and velocities
    [xi0, p_H, p_1f, p_2f, p_1c, p_2c] = position2(n0, x2, t2, xi0, p_H, p_1f, p_2f, p_1c, p_2c);
    [v_H] = velocity(n0,x2,v_H);
    slope_vet = [slope_vet; slope * ones(length(xp(1:end-1,1)), 1)];
    time_vet= [time_vet;time_vet(end)+ t(1:end-1)];

    if rem(n0,2) == 1
        rx=[rx;xp(1:end-1,1) xp(1:end-1,2) xp(1:end-1,3) xp(1:end-1,4) xp(1:end-1,5) xp(1:end-1,6)];
    else
        rx=[rx;xp(1:end-1,3) xp(1:end-1,4) xp(1:end-1,1) xp(1:end-1,2) xp(1:end-1,5) xp(1:end-1,6)];
    end    

    %sqrt((p_1f(end,1)-p_2f(end,1))^2+(p_1f(end,2)-p_2f(end,2))^2) falcata

end



animateWalker(p_H, p_1c, p_1f, p_2c, p_2f, -slope_vet,v_H,"CCC",0); %<-ULTIMO FLAG VIDEO

%plot_trajectory(rx)

% Analisi effetto della massa m_H
% analyze_mH_variation(x0, 100, 'effect_of_mh_on_final_state.pdf');

% Analisi effetto del rapporto delle masse
% analyze_mass_ratio_variation(x0, 1000, 'effect_of_mass_ratio_on_fixed_point.pdf');


%Poincare map 
% analyze_poincare_map(xf);

%plot_velocity(v_H,time_vet)
%exportgraphics(gcf, 'velocity_controlled.pdf', 'ContentType', 'vector',
%dColor', 'none');trt
%exportgraphics(gcf, 'traj1.pdf', 'ContentType', 'vector', 'BackgroundColor', 'none');