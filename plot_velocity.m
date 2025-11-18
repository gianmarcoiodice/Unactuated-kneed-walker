function [] = plot_velocity(v_H,time_vet)
% Compute the norm of the instantaneous velocity
vel_norm = sqrt(v_H(:,1).^2 + v_H(:,2).^2);

% Apply moving average filter (e.g., 10000-point window)
windowSize = 10000;
vel_norm_filtered = movmean(vel_norm, windowSize);

% Plot comparison: instantaneous vs. filtered velocity
figure;
plot(time_vet(1:end-1), vel_norm, 'b', 'LineWidth', 1.2); hold on;
plot(time_vet(1:end-1), vel_norm_filtered, 'r', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Speed [m/s]');
title('Comparison of Instantaneous and Filtered Speed');
legend('Instantaneous Speed', 'Moving Average');
grid on;


end
