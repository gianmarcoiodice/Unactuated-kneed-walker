clear all; close all;clc
%JongRok Lee, 2020 11 25
global m_s m_t m_H a_s a_t b_s b_t l_s l_t L g phi_init



% INITIALIZATION ----------------------------------------------------------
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

stato_1_vari=linspace(-0.42, 0.36, 20); %0.1877
stato_3_vari=linspace(-2, 4, 20);  %-0.2884

xFIN=[0.188185440024282	-1.10958743879067	-0.288985440024282	-0.0571487345009272	-0.288985440024282	-0.0571487345009272];
map=zeros(length(stato_1_vari),length(stato_3_vari));
tot_iter = length(stato_1_vari) * length(stato_3_vari); % totale combinazioni
count = 0;  % inizializza contatore
for i=1:length(stato_1_vari)
    for j=1:length(stato_3_vari)

        count = count + 1;
        perc = (count / tot_iter) * 100;
        if mod(perc, 1) == 0
            fprintf('Simulazione: (%.2f%%)\n', perc);
        end   
        cycle = 4;                   % numero di cicli da simulare
        phi_init = 0.0504;           % inclinazione piano (in radianti)
        
        
        x0 = [stato_1_vari(i),-1.1014, stato_3_vari(j) ,-0.0399, -0.2884, -0.0399];
        
        % === ODE solver options for event detection ===
        options1 = odeset('events', @event_kneestrike, 'reltol', 1e-6);  % for kneestrike 
        %La funzione evento si attiva quando y_end_thsw == 0, cioè quando la punta del piede swing tocca terra.
        
        options2 = odeset('events', @event_heelstrike, 'reltol', 1e-6);  % for heelstrike
        
        % === Time settings ===
        del_t = 0.001;          % Sampling time (1 ms)
        tspan = 0:del_t:1;      % Simulation time for each phase
        slope = phi_init / (180/pi); % Convert initial slope to degrees
        
        % === Initialize storage variables ===
        rx = []; xi0 = [0 0];
        
        for n0 = 1:cycle
            t = []; xf(n0,:) = x0; xp=[]; 
            [t1, x1] = ode45(@state_3Dof, tspan, x0, options1); 
            thdot_plus1 = Kneejump(x1);  % apply kneestrike jump
            x0 = [x1(end,1) thdot_plus1(1) x1(end,3) thdot_plus1(2)];  % new state
            xp = [xp; x1(1:end-1,:)]; % collect data
            t = t1(1:end-1);  % collect data
        
            % ---- Second phase: locked knee dynamics (2-link) ----
            [t2, x2] = ode45(@state_2Dof, tspan, x0, options2);
            thdot_plus2 = Heeljump(x2);  % apply heelstrike jump
            x0 = [x2(end,3) thdot_plus2(1) x2(end,1) thdot_plus2(2) x2(end,1) thdot_plus2(2)];
        
        end
        if norm(xFIN(1:2)-xf(end,1:2))<0.1
            map(j,i)=1;
        end
    end
end
save("map.mat", "map")

stop

stato_1_vari=linspace(-0.42, 0.36, 200); %0.1877
stato_3_vari=linspace(-2, 4, 200);  %-0.2884
load("map_q1_q3")
map_bin = double(map > 0.5);  % se serve binarizzare

% Valore target
target_theta1 = 0.1877;
target_theta2 = -0.2884;

% Trova l'indice del valore più vicino negli array di stato
[~, idx_theta1] = min(abs(stato_1_vari - target_theta1));
[~, idx_theta2] = min(abs(stato_3_vari - target_theta2));

% Imposta il valore nella mappa binaria a 2
map_bin(idx_theta2, idx_theta1) = 2;

% Visualizzazione aggiornata
figure;
imagesc(stato_1_vari, stato_3_vari, map_bin);
colormap([1 1 1; 0 0 0; 1 0 0]);  % bianco, nero, rosso
caxis([0 2]);
axis xy;
xlabel('${\theta}_1(0)$', 'Interpreter', 'latex', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('${\theta}_2(0)$', 'Interpreter', 'latex', 'FontSize', 12, 'FontWeight', 'bold');
title('Basin of Attraction', 'FontSize', 14, 'FontWeight', 'bold');
hold on;

% Aggiungi marcatore stellina
plot(target_theta1, target_theta2, '*', 'MarkerSize', 10, 'LineWidth', 2, 'Color', [1 0.6 0]); % giallo/arancio

% Aggiungi legenda
h1 = patch(NaN, NaN, [0 0 0]);
h2 = patch(NaN, NaN, [1 1 1]);
h3 = plot(NaN, NaN, '*', 'MarkerSize', 10, 'LineWidth', 2, 'Color', [1 0.6 0]); % stessa stellina
legend([h1 h2 h3], {'Limit Cycle', 'Unstable', 'default state'}, ...
    'Location', 'southoutside', 'Orientation', 'horizontal');




% Definizione assi di stato
stato_2_vari = linspace(-2.5, 0, 200); 
stato_4_vari = linspace(-4, 8, 200);  

% Carica la mappa
load("map_q2_q4")
map_bin = double(map > 0.5);  % binarizza la mappa se necessario

% Valore target
target_theta1_dot = -1.1014;
target_theta2_dot = -0.0399;

% Trova l'indice del valore più vicino negli array di stato
[~, idx_theta1] = min(abs(stato_2_vari - target_theta1_dot));
[~, idx_theta2] = min(abs(stato_4_vari - target_theta2_dot));

% Imposta il valore nella mappa binaria a 2 (solo per colormap)
map_bin(idx_theta2, idx_theta1) = 2;

% Visualizzazione aggiornata
figure;
imagesc(stato_2_vari, stato_4_vari, map_bin);
colormap([1 1 1; 0 0 0; 1 0 0]);  % bianco (0), nero (1), rosso (2)
caxis([0 2]);
axis xy;
xlabel('$\dot{\theta}_1(0)$', 'Interpreter', 'latex', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('$\dot{\theta}_2(0)$', 'Interpreter', 'latex', 'FontSize', 12, 'FontWeight', 'bold');
title('Basin of Attraction', 'FontSize', 14, 'FontWeight', 'bold');
hold on;

% Aggiungi marcatore stellina sul punto target
plot(target_theta1_dot, target_theta2_dot, '*', 'MarkerSize', 10, 'LineWidth', 2, 'Color', [1 0.6 0]);  

% Aggiungi legenda
h1 = patch(NaN, NaN, [0 0 0]);         % nero -> Limit Cycle
h2 = patch(NaN, NaN, [1 1 1]);         % bianco -> Unstable
h3 = plot(NaN, NaN, '*', 'MarkerSize', 10, 'LineWidth', 2, 'Color', [1 0.6 0]);  % stellina
legend([h1 h2 h3], {'Limit Cycle', 'Unstable', 'Default State'}, ...
    'Location', 'southoutside', 'Orientation', 'horizontal');

%exportgraphics(gcf, 'basin_of_attractionq2_q4.pdf', 'ContentType', 'vector', 'BackgroundColor', 'none');