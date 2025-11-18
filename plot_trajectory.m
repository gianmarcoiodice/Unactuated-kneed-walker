function plot_trajectory(rx)
% plot_phase_plane - Plots the phase portraits for the kneed walker model
%
% Inputs:
%   rx - Matrix of simulation data
%        Columns:
%        rx(:,1) - q1 (hip angle of right leg)
%        rx(:,2) - q1_dot (angular velocity of right leg)
%        rx(:,5) - q2 (knee angle of right leg)
%        rx(:,6) - q2_dot (angular velocity of knee joint)
%

    figure;

    % --- Plot 1: Limit cycle trajectory for upper link of right leg ---

    plot(rx(:,1), rx(:,2), 'LineWidth', 2);
    xlabel('$\theta_1$ (rad)', 'Interpreter', 'latex');
    ylabel('$\dot{\theta}_1$ (rad/s)', 'Interpreter', 'latex');
    title('trajectory: Upper Link of Right Leg', 'Interpreter', 'latex');
    grid on;
    axis tight;

end
