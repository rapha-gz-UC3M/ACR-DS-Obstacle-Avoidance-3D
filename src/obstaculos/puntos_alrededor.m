function [x0s, etiquetas] = puntos_alrededor(c, att, d_atras, r)
%PUNTOS_ALREDEDOR Puntos iniciales ENCIMA, DEBAJO y a los LADOS de un obstaculo.
%
%   [x0s, etiquetas] = puntos_alrededor(c, att, d_atras, r)
%
%   Se colocan "detras" del obstaculo (centro c) respecto al atractor, a
%   una distancia d_atras a lo largo de u = (att - c)/|att - c|, y
%   desplazados r en un plano perpendicular a u:
%     ez : vertical (proyectada perpendicular a u)  -> arriba / abajo
%     el : lateral  (u x ez)                        -> izquierda / derecha
%   mas las 4 diagonales: 8 puntos en total.

u  = (att - c) / norm(att - c);
ez = [0;0;1] - ([0;0;1]'*u) * u;  ez = ez / norm(ez);
el = cross(u, ez);
base = c - d_atras * u;
dirs = [ ez, -ez, el, -el, (ez+el)/sqrt(2), (-ez-el)/sqrt(2), (ez-el)/sqrt(2), (-ez+el)/sqrt(2) ];
etiquetas = {'arriba', 'abajo', 'izquierda', 'derecha', ...
             'arriba-izq.', 'abajo-der.', 'arriba-der.', 'abajo-izq.'};
x0s = repmat(base, 1, size(dirs,2)) + r * dirs;
end
