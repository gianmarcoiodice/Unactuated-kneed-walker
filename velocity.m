function [v_H] = velocity(n0,x,v_H)
global L 
v_Hp = L* [-cos(x(1:end-1,1)).*x(1:end-1,2) -sin(x(1:end-1,1)).*x(1:end-1,2)];
v_H = [v_H; v_Hp];
end
