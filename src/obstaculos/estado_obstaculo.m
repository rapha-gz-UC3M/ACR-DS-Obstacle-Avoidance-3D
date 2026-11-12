function [c, c_dot, R, w] = estado_obstaculo(obs, t)
%ESTADO_OBSTACULO Pose and velocity of the obstacle at time t.
%
%   [c, c_dot, R, w] = estado_obstaculo(obs, t)
%
%   c, c_dot : position and linear velocity of the centre
%   R        : orientation R(t) = Rot(w, |w| t) * R0  (rotation at constant
%              angular velocity w about the world axes)
%   w        : angular velocity [rad/s]
%
%   The velocity of a point x attached to the obstacle is
%       x_dot_o(x) = c_dot + w x (x - c)
%   (same as xd + w x (x - x0) in linear_modulations.py of exercise 2).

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
