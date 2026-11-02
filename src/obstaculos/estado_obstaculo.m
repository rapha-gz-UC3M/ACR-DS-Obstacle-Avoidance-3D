function [c, c_dot, R, w] = estado_obstaculo(obs, t)
%ESTADO_OBSTACULO Pose y velocidad del obstaculo en el instante t.
%
%   [c, c_dot, R, w] = estado_obstaculo(obs, t)
%
%   c, c_dot : posicion y velocidad lineal del centro
%   R        : orientacion R(t) = Rot(w, |w| t) * R0  (giro a velocidad
%              angular constante w alrededor de los ejes del mundo)
%   w        : velocidad angular [rad/s]
%
%   La velocidad de un punto x "pegado" al obstaculo es
%       x_dot_o(x) = c_dot + w x (x - c)
%   (igual que xd + w x (x - x0) en linear_modulations.py del ejercicio 2).

if ~isempty(obs.mov)
    cc    = obs.mov(t);
    c     = cc(:,1);
    c_dot = cc(:,2);
else
    c     = obs.c0 + obs.vel * t;
    c_dot = obs.vel;
end

w = obs.w;
R = obs.R;
ang = norm(w) * t;
if ang > 0
    k = w / norm(w);
    K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
    R = (eye(3) + sin(ang)*K + (1 - cos(ang))*(K*K)) * obs.R;   % Rodrigues
end
end
