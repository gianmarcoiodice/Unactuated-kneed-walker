function [xi0, p_H, p_1f, p_2f, p_1c, p_2c] = position2(n0, x, t, xi0, p_H, p_1f, p_2f, p_1c, p_2c)
global L l_s l_t

if rem(n0,2) == 1
    % Leg 1 (stance)
    p_01f = repmat(xi0, length(t), 1);
    p_01c = p_01f + l_s * [-sin(x(:,1)), cos(x(:,1))];
    p_Hpb = p_01f + L * [-sin(x(:,1)), cos(x(:,1))];

    % Leg 2 (swing)
    p_02c = p_Hpb + l_t * [sin(x(:,3)), -cos(x(:,3))];
    p_02f = p_Hpb + L   * [sin(x(:,3)), -cos(x(:,3))];

    % Store points
    p_H  = [p_H;  p_Hpb(1:end-1,:)];
    p_1f = [p_1f; p_01f(1:end-1,:)];
    p_2f = [p_2f; p_02f(1:end-1,:)];
    p_1c = [p_1c; p_01c(1:end-1,:)];
    p_2c = [p_2c; p_02c(1:end-1,:)];

    % Update origin
    xi0 = p_02f(end,:);

else
    % Leg 2 (stance)
    p_02f = repmat(xi0, length(t), 1);
    p_02c = p_02f + l_s * [-sin(x(:,1)), cos(x(:,1))];
    p_Hpb = p_02f + L * [-sin(x(:,1)), cos(x(:,1))];

    % Leg 1 (swing)
    p_01c = p_Hpb + l_t * [sin(x(:,3)), -cos(x(:,3))];
    p_01f = p_Hpb + L   * [sin(x(:,3)), -cos(x(:,3))];

    % Store points
    p_H  = [p_H;  p_Hpb(1:end-1,:)];
    p_1f = [p_1f; p_01f(1:end-1,:)];
    p_2f = [p_2f; p_02f(1:end-1,:)];
    p_1c = [p_1c; p_01c(1:end-1,:)];
    p_2c = [p_2c; p_02c(1:end-1,:)];

    % Update origin
    xi0 = p_01f(end,:);
end
end
