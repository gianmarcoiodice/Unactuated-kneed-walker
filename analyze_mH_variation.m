function analyze_mH_variation(x0_base, N, filename)
    % Analizza l'effetto di m_H sullo stato finale xf
    % x0_base: stato iniziale 6x1
    % N: numero di punti da campionare su m_H
    % filename: nome file per PDF output

    global m_s m_t m_H a_s a_t b_s b_t l_s l_t L g phi_init

    % Parametri solver
    del_t = 0.001;
    tspan = 0:del_t:1;
    options1 = odeset('events', @event_kneestrike, 'reltol', 1e-6);
    options2 = odeset('events', @event_heelstrike, 'reltol', 1e-6);

    % Sweep della massa m_H
    mH_vec = linspace(0.05, 5, N);
    xf_all = zeros(N, 6);

    for i = 1:N
        m_H = mH_vec(i);  % aggiorna la massa
        x0 = x0_base;
        fprintf('Progress: %3.0f%%\n', (i/N)*100);

        for n = 1:20  % cicli fissi per convergere
            [~, x1] = ode45(@state_3Dof, tspan, x0, options1);
            thdot_plus1 = Kneejump(x1);
            x0 = [x1(end,1) thdot_plus1(1) x1(end,3) thdot_plus1(2)];

            [~, x2] = ode45(@state_2Dof, tspan, x0, options2);
            thdot_plus2 = Heeljump(x2);
            x0 = [x2(end,3) thdot_plus2(1) x2(end,1) thdot_plus2(2) x2(end,1) thdot_plus2(2)];
        end

        xf_all(i,:) = x0;
    end

    % Plot
    figure;
    hold on;
    for k = 1:6
        plot(mH_vec, xf_all(:,k), 'LineWidth', 2, ...
            'DisplayName', ['$x_f[', num2str(k), ']$']);
    end
    xlabel('$m_H$ (kg)', 'Interpreter', 'latex');
    ylabel('$x_f$ component', 'Interpreter', 'latex');
    title('Effect of $m_H$ on Final State $x_f$', 'Interpreter', 'latex');
    legend('Interpreter', 'latex', 'Location', 'best');
    grid on;
    set(gca, 'FontSize', 14);
    xlim([min(mH_vec), 3]);

    % Salva PDF
    set(gcf, 'Units', 'inches');
    figPos = [0, 0, 4.5, 4.5];
    set(gcf, 'Position', figPos);
    set(gcf, 'PaperUnits', 'inches');
    set(gcf, 'PaperSize', figPos(3:4));
    set(gcf, 'PaperPosition', [0, 0, figPos(3), figPos(4)]);
    print(gcf, filename, '-dpdf');
end
