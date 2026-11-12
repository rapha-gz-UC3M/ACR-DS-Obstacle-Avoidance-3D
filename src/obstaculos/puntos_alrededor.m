function [x0s, etiquetas] = puntos_alrededor(c, att, d_atras, r)
%PUNTOS_ALREDEDOR Starting points ABOVE, BELOW and at the SIDES of an obstacle.
%
%   [x0s, etiquetas] = puntos_alrededor(c, att, d_atras, r)
%
%   They are placed "behind" the obstacle (centre c) with respect to the
%   attractor, at a distance d_atras along u = (att - c)/|att - c|, and
%   shifted by r in a plane perpendicular to u:
%     ez : vertical (projected perpendicular to u)  -> above / below
%     el : lateral  (u x ez)                        -> left / right
%   plus the 4 diagonals: 8 points in total.

u  = (att - c) / norm(att - c);
ez = [0;0;1] - ([0;0;1]'*u) * u;  ez = ez / norm(ez);
el = cross(u, ez);
base = c - d_atras * u;
dirs = [ ez, -ez, el, -el, (ez+el)/sqrt(2), (-ez-el)/sqrt(2), (ez-el)/sqrt(2), (-ez+el)/sqrt(2) ];
etiquetas = {'above', 'below', 'left', 'right', ...
             'above-left', 'below-right', 'above-right', 'below-left'};
x0s = repmat(base, 1, size(dirs,2)) + r * dirs;
end
