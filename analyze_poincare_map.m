function analyze_poincare_map(xf)
% ANALYZE_POINCARE_MAP Analizza la stabilità del ciclo limite
%   xf: matrice Nx6 degli stati post-heelstrike (cicli x stato)
%
%   Include:
%     - Controllo di convergenza al ciclo limite
%     - Analisi della stabilità nello stato ridotto (α, q1_dot, q2_dot)
%     - Analisi nello stato completo (q1, q1_dot, ..., q3_dot)
%     - Plot nel piano complesso con cerchio unitario

    disp("=== ANALISI DELLA MAPPA DI POINCARÉ ===");

    %% === Convergenza: distanza tra ultimi due stati ===
    eps_conv = 1e-3;  % soglia di convergenza
    xn     = xf(end, :)';
    xn_1   = xf(end-1, :)';
    dist = norm(xn - xn_1);  % norma 2

    fprintf("Distanza tra ultimi due stati: %.6f\n", dist);
    if dist > eps_conv
        disp("✘ Il sistema NON ha raggiunto il ciclo limite (distanza > 0.001).");
        disp("    → L'analisi di stabilità è scartata per evitare risultati fuorvianti.");
        return;
    else
        disp("✔ Convergenza confermata (ciclo limite raggiunto).");
    end
    disp("--------------------------------------------------");

    %% === ANALISI STATO RIDOTTO ===
    alpha = xf(:,1) - xf(:,3);     % α = q1 - q2
    q1_dot = xf(:,2);
    q2_dot = xf(:,4);
    xr = [alpha, q1_dot, q2_dot];  % Stato ridotto

    x_star_r = xr(end, :)';        % Punto fisso ridotto

    Xr = xr(1:end-1,:)' - x_star_r;
    Yr = xr(2:end,:)'   - x_star_r;

    Ar = Yr * pinv(Xr);
    eig_Ar = eig(Ar);

    disp("→ Stato ridotto (α, q1̇, q2̇)");
    disp("Autovalori della Jacobiana Ar:");
    disp(eig_Ar);

    if all(abs(eig_Ar) < 1)
        disp("✔ Il ciclo limite ridotto è localmente asintoticamente stabile.");
    elseif any(abs(eig_Ar) > 1)
        disp("✘ Il ciclo limite ridotto è instabile.");
    else
        disp("⚠ Stabilità marginale nello spazio ridotto.");
    end
    disp("--------------------------------------------------");

    % === PLOT autovalori ridotti ===
    figure;
    hold on;
    theta = linspace(0, 2*pi, 300);
    plot(cos(theta), sin(theta), 'r--', 'LineWidth', 1.2);  % cerchio unitario
    plot(real(eig_Ar), imag(eig_Ar), 'k.', 'MarkerSize', 15);
    xlabel('Re'); ylabel('Im');
    title('Eigenvalues of the Jacobian A (Reduced State)');
    axis equal;
    grid on;
    xlim([-1.2, 1.2]); ylim([-1.2, 1.2]);

    %% === ANALISI STATO COMPLETO ===
    xc = xf;                       
    x_star_c = xc(end, :)';        

    Xc = xc(1:end-1,:)' - x_star_c;
    Yc = xc(2:end,:)'   - x_star_c;

    Ac = Yc * pinv(Xc);
    eig_Ac = eig(Ac);

    disp("→ Stato completo (q1, q1̇, q2, q2̇, q3, q3̇)");
    disp("Autovalori della Jacobiana Ac:");
    disp(eig_Ac);

    if all(abs(eig_Ac) < 1)
        disp("✔ Il ciclo limite completo è localmente asintoticamente stabile.");
    elseif any(abs(eig_Ac) > 1)
        disp("✘ Il ciclo limite completo è instabile.");
    else
        disp("⚠ Stabilità marginale nello spazio completo.");
    end

    % === PLOT autovalori completi ===
    figure;
    hold on;
    plot(cos(theta), sin(theta), 'r--', 'LineWidth', 1.2);
    plot(real(eig_Ac), imag(eig_Ac), 'k.', 'MarkerSize', 15);
    xlabel('Re'); ylabel('Im');
    title('Eigenvalues of the Jacobian A (Full State)');
    axis equal;
    grid on;
    xlim([-1.2, 1.2]); ylim([-1.2, 1.2]);

    disp("==================================================");

    figure(3); clf;
    plot(xf(:,1), xf(:,2), 'k', 'LineWidth', 1.5); hold on;
    plot(xf(1,1), xf(1,2), 'r*', 'MarkerSize', 8); grid on;
    
    xlabel('$\theta_1$ (rad)', 'Interpreter', 'latex');
    ylabel('$\dot{\theta}_1$ (rad/s)', 'Interpreter', 'latex');
    title('Post-impact states: ($\theta_1$, $\dot{\theta}_1$)', 'Interpreter', 'latex');
    set(gca, 'FontSize', 16);

    figure(4); clf;
    plot(xf(:,3), xf(:,4), 'k', 'LineWidth', 1.5); hold on;
    plot(xf(1,3), xf(1,4), 'r*', 'MarkerSize', 8); grid on;
    
    xlabel('$\theta_2$ (rad)', 'Interpreter', 'latex');
    ylabel('$\dot{\theta}_2$ (rad/s)', 'Interpreter', 'latex');
    title('Post-impact states: ($\theta_2$, $\dot{\theta}_2$)', 'Interpreter', 'latex');
    set(gca, 'FontSize', 16);


end

