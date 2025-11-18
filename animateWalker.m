function animateWalker(p_H, p_1c, p_1f, p_2c, p_2f, slope,v_H,videoName, recordVideo)
% animateWalker - Animates a kneed walker and optionally saves the video as .mp4
%
% Usage:
%   animateWalker(p_H, p_1c, p_1f, p_2c, p_2f, slope, vel_vet, videoName, recordVideo)
%
% Inputs:
%   p_H         - [N x 2] Hip positions
%   p_1c        - [N x 2] Knee 1 positions
%   p_1f        - [N x 2] Foot 1 positions
%   p_2c        - [N x 2] Knee 2 positions
%   p_2f        - [N x 2] Foot 2 positions
%   slope       - [N x 1] Slope angle in degrees
%   vel_vet     - [N x 1] Robot velocity at each time step
%   videoName   - String, name of the output .mp4 file (required if recordVideo = true)
%   recordVideo - Boolean flag: true to record video, false for animation only

    if recordVideo
        v = VideoWriter(videoName, 'MPEG-4');
        v.FrameRate = 30;
        open(v);
    end

    for i = 1:120:length(p_H)
        figure(1); clf; hold on; grid on;

        % ==== Rilevamento gamba d'appoggio ====
        if i < length(p_H)  
            
            delta_y1 = abs(p_1f(i+1,2) - p_1f(i,2));
            delta_y2 = abs(p_2f(i+1,2) - p_2f(i,2));
        
            % Piede "più fermo" è quello d'appoggio
            if delta_y1 < delta_y2
                support_foot = p_1f(i,:);
            else
                support_foot = p_2f(i,:);
            end
        else
            
            if p_1f(i,2) < p_2f(i,2)
                support_foot = p_1f(i,:);
            else
                support_foot = p_2f(i,:);
            end
        end

        % ==== Terreno inclinato ====
        theta = deg2rad(slope(i));
        dir_vector = [cos(theta), sin(theta)];
        ortho_vector = [-sin(theta), cos(theta)];

        ground_span = 20;
        ground_start = support_foot - ground_span/2 * dir_vector;
        ground_end   = support_foot + ground_span/2 * dir_vector;

        y_offset = -5;
        patch_1 = ground_start + y_offset * ortho_vector;
        patch_2 = ground_end   + y_offset * ortho_vector;

        fill([ground_start(1), ground_end(1), patch_2(1), patch_1(1)], ...
             [ground_start(2), ground_end(2), patch_2(2), patch_1(2)], ...
             [0.2 0.6 0.2], 'EdgeColor', 'none');

        % ==== Giunti ====
        plot(p_H(i,1), p_H(i,2), 'ko', 'MarkerSize', 18, 'MarkerFaceColor', 'k');
        plot(p_1c(i,1), p_1c(i,2), 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'k');
        plot(p_2c(i,1), p_2c(i,2), 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'k');

        % ==== Gambe ====
        plot([p_1f(i,1), p_1c(i,1)], [p_1f(i,2), p_1c(i,2)], 'b-', 'LineWidth', 2);
        plot([p_1c(i,1), p_H(i,1)], [p_1c(i,2), p_H(i,2)], 'b-', 'LineWidth', 2);
        plot([p_2f(i,1), p_2c(i,1)], [p_2f(i,2), p_2c(i,2)], 'r-', 'LineWidth', 2);
        plot([p_2c(i,1), p_H(i,1)], [p_2c(i,2), p_H(i,2)], 'r-', 'LineWidth', 2);

        % ==== Impostazioni assi ====
        axis equal;
        axis([-1 + p_H(i,1), 5 + p_H(i,1), -2 + p_H(i,2), 2 + p_H(i,2)]);
        title(sprintf('Kneed Walker Simulation - Velocità: %.2f m/s', norm(v_H(i))));
        xlabel('x [m]');
        ylabel('y [m]');

        % ==== Salvataggio frame ====
        if recordVideo
            frame = getframe(gcf);
            writeVideo(v, frame);
        else
            pause(0.01);
        end
    end

    if recordVideo
        close(v);
        disp(['Video saved as ', videoName]);
    end
end
