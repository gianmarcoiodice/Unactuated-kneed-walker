function [valu, isterm, direc] = event_heelstrike(t,x)
global phi_init L


x_end_thsw = -L*sin(x(1)+phi_init) + L*sin(x(3)+phi_init);
y_end_thsw =  L*cos(x(1)+phi_init) - L*cos(x(3)+phi_init);
scuffing = (x_end_thsw <= 0); 

valu   = y_end_thsw;
isterm = ~scuffing; %Se 1, l'integrazione si ferma all’evento
direc  = -1;   %   quando l'angolo sta scendendo attraverso 0 (da positivo a negativo) 
