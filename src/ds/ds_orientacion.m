function [w, theta] = ds_orientacion(R, R_goal, k_w, w_max)
%DS_ORIENTACION Sistema dinamico de orientacion en SO(3) (extension a SE(3)).
%
%   [w, theta] = ds_orientacion(R, R_goal, k_w, w_max)
%
%   w = k_w * log(R_goal R')^v = k_w * theta * k      (velocidad angular deseada)
%
%   donde (k, theta) es el eje-angulo de la rotacion que lleva R a R_goal.
%   Con R_dot = [w]x R el angulo de error cumple  theta_dot = -k_w theta,
%   asi que V_o = theta^2 es una funcion de Lyapunov:
%       V_o_dot = -2 k_w theta^2 < 0       (estable para theta < pi)
%   y la orientacion converge exponencialmente a R_goal. Igual que en
%   traslacion, se satura |w| <= w_max conservando la direccion.

e = error_orientacion(R_goal, R);      % theta * k (en el sistema del mundo)
theta = norm(e);
w = k_w * e;
nw = norm(w);
if nw > w_max
    w = w * (w_max / nw);
end
end
