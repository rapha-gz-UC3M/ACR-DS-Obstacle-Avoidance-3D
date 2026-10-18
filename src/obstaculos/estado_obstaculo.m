function [c, c_dot] = estado_obstaculo(obs, t)
%ESTADO_OBSTACULO Posicion y velocidad del centro del obstaculo en el instante t.
if ~isempty(obs.mov)
    cc    = obs.mov(t);
    c     = cc(:,1);
    c_dot = cc(:,2);
else
    c     = obs.c0 + obs.vel * t;
    c_dot = obs.vel;
end
end
