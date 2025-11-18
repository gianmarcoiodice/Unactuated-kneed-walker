function [valu, isterm, direc] = event_kneestrike(t,x)
global phi_init L


x_end_thsw = -L*sin(x(1)+phi_init) + L*sin(x(3)+phi_init);
y_end_thsw =  x(3) - x(5);

%Quando value == 0, l’evento si verifica
valu   = y_end_thsw;
isterm = 1;   % fermare l’integrazione all’evento
direc  = -1;   % solo se il valore sta scendendo %(da positivo a negativo) 
