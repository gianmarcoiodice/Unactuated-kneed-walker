clear all; close all;clc
%JongRok Lee, 2020 11 25
global m_s m_t m_H a_s a_t b_s b_t l_s l_t L g phi_init



% INITIALIZATION ----------------------------------------------------------
        % Parametri geometrici (Tabella 3.1)
        a_s = 0.375;    % parte inferiore della gamba sotto il CoM
        b_s = 0.125;    % parte superiore della gamba sopra il CoM
        a_t = 0.175;    % parte inferiore della coscia sotto il CoM
        b_t = 0.325;    % parte superiore della coscia sopra il CoM
        
        % Lunghezze derivate
        l_s = a_s + b_s;         % lunghezza totale shank
        l_t = a_t + b_t;         % lunghezza totale thigh
        L   = l_s + l_t;         % lunghezza gamba stance
        
        % Masse (Tabella 3.1)
        m_H = 0.5;      % massa del bacino3
        m_t = 0.5;      % massa della coscia
        m_s = 0.05;     % massa della gamba
        
        % Gravità
        g = 9.81;       % accelerazione gravitazionale [m/s^2]
        d2r = pi/180;

        

% Valore iniziale
x0 = [0.1877, -1.1014, -0.2884, -0.0399, -0.2884, -0.0399];
% Numero di campioni da generare
nSamples = 40;
% Percentuale di variazione (20%)
variation = 0.2;
% Prealloca matrice
samples_x0 = zeros(nSamples, length(x0));
% Genera i campioni
for i = 1:nSamples
    % Fattori casuali tra 0.8 e 1.2
    factors = 1 + (2*variation*rand(1, length(x0)) - variation);
    samples_x0(i, :) = x0 .* factors;
end
% Crea una tabella con intestazioni
T = array2table(samples_x0, ...
    'VariableNames', {'x1', 'x2', 'x3', 'x4', 'x5', 'x6'});
% Mostra la tabella
disp(T)


% Esempi (modifica con i tuoi dati reali)

phi_init=linspace(0.0504-0.03, 0.0504+0.03, 20)';
nSamples = size(samples_x0, 1);         % Es. 40 campioni di x0
% Prealloca la tabella
totalRows = length(phi_init) * nSamples;
% Colonna 1: angoli phi_init ripetuti per ogni x0
phi_col = repelem(phi_init, nSamples, 1);  % Ripete ciascun phi_init nSamples volte
% Colonne 2–7: ripeti tutti i samples_x0 per ogni phi_init
x0_block = repmat(samples_x0, length(phi_init), 1);
% Colonna 8: inizializzata a zeri
zero_col = zeros(totalRows, 1);
% Combina tutte le clonne in una matrice
full_data = [phi_col, x0_block, zero_col];
% Converti in tabella
T = array2table(full_data, ...
    'VariableNames', {'phi_init', 'x1', 'x2', 'x3', 'x4', 'x5', 'x6', 'result'});
% Visualizza
%disp(T)

index=0;
count = 0;  % inizializza contatore


tot_iter = length(phi_init) * nSamples; % totale combinazioni

for i=1:length(phi_init)
    for j=1:nSamples

        count = count + 1;
        perc = (count / tot_iter) * 100;
        if mod(perc, 1) == 0
            fprintf('Simulazione: (%.2f%%)\n', perc);
        end   
        cycle = 6;                   % numero di cicli da simulare
                   % inclinazione piano (in radianti)
        
        
        x0 = samples_x0(j,:);
        
        % === ODE solver options for event detection ===
        options1 = odeset('events', @event_kneestrike, 'reltol', 1e-6);  % for kneestrike 
        %La funzione evento si attiva quando y_end_thsw == 0, cioè quando la punta del piede swing tocca terra.
        
        options2 = odeset('events', @event_heelstrike, 'reltol', 1e-6);  % for heelstrike
        
        % === Time settings ===
        del_t = 0.001;          % Sampling time (1 ms)
        tspan = 0:del_t:1;      % Simulation time for each phase
        slope = phi_init(i) / d2r; % Convert initial slope to degrees
        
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
        index = index + 1;
        if norm(xf(end-1,1:2) - xf(end,1:2)) < 0.1
            full_data(length(phi_init)*(i-1)+j,8) = 1;
        end
    end
end

T = array2table(full_data, ...
    'VariableNames', {'phi_init', 'x1', 'x2', 'x3', 'x4', 'x5', 'x6', 'result'});

disp(T)
sum(full_data(:,8))