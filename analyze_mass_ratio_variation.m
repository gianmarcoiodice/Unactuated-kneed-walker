function analyze_mass_ratio_variation(x0_base, N, filename)
    % Analizza l'effetto del rapporto m_t/m_s sul punto fisso x*
    % x0_base: stato iniziale 6x1
    % N: numero di valori del rapporto m_t / m_s da simulare
    % filename: nome file PDF da salvare

    global m_s m_t m_H a_s a_t b_s b_t l_s l_t L g phi_init

    % Inizializzazione
    r_vec = linspace(1, 40, N);  % rapporto m_t / m_s
    xf_all = zeros(N, 6);

    % Solver
    del_t = 0.001;
    tspan = 0:del_t:1;
    options1 = odeset('events', @event_kneestrike, 'reltol', 1e-6);
    options2 = odeset('events', @event_heelstrike, 'reltol', 1e-6);

    for i = 1:N
        r = r_vec(i);
        m_t = r * m_s;  % aggiorna massa coscia
        x0 = x0_base;
        fprintf('Progress: %3.0f%%\n', (i/N)*100);

        for n = 1:20  % cicli per convergere al punto fisso
            [~, x1] = ode45(@state_3Dof, tspan, x0, options1);
            thdot_plus1 = Kneejump(x1);
            x0 = [x1(end,1), thdot_plus1(1), x1(end,3), thdot_plus1(2)];

            [~, x2] = ode45(@state_2Dof, tspan, x0, options2);
            thdot_plus2 = Heeljump(x2);
            x0 = [x2(end,3), thdot_plus2(1), x2(end,1), thdot_plus2(2), x2(end,1), thdot_plus2(2)];
        end

        xf_all(i,:) = x0;  % salva stato finale
    end

    % === Plot ===
    figure;
    hold on;
    for k = 1:6
        plot(r_vec, xf_all(:,k), 'LineWidth', 1.5, ...
            'DisplayName', ['$x^*_{', num2str(k), '}$']);
    end
    xlabel('$r = \frac{m_t}{m_s}$', 'Interpreter', 'latex');
    ylabel('Fixed point component $x^*$', 'Interpreter', 'latex');
    title('Effect of mass ratio $m_t/m_s$ on fixed point $x^*$', 'Interpreter', 'latex');
    legend('Interpreter', 'latex', 'Location', 'best');
    grid on;
    set(gca, 'FontSize', 14);
    xlim([min(r_vec), max(r_vec)]);

    % === Salvataggio PDF ===
    set(gcf, 'Units', 'inches');
    figPos = [0, 0, 5, 5];
    set(gcf, 'Position', figPos);
    set(gcf, 'PaperUnits', 'inches');
    set(gcf, 'PaperSize', figPos(3:4));
    set(gcf, 'PaperPosition', [0, 0, figPos(3), figPos(4)]);
    print(gcf, filename, '-dpdf');
end
