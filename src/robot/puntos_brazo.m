function [P, O, idx, Z] = puntos_brazo(robot, q, n_por_eslabon)
%PUNTOS_BRAZO Puntos muestreados a lo largo del brazo (colisiones y repulsion).
%
%   [P, O, idx, Z] = puntos_brazo(robot, q, n_por_eslabon)
%
%   P   : 3 x Np puntos desde el hombro hasta la BRIDA (sin la herramienta,
%         cuyo extremo ya lo protege la modulacion del DS)
%   O   : 3 x (n+2) origenes de los sistemas D-H (base=0, 1..n) y punta de
%         la herramienta (ultima columna)
%   idx : 1 x Np eslabon al que pertenece cada punto (lo mueven q1..q_idx)
%   Z   : 3 x (n+1) ejes z_0..z_n (eje de la articulacion k = z_{k-1})
%
%   Encadena las matrices D-H de cada eslabon (Link.A de la toolbox).

if nargin < 3, n_por_eslabon = 4; end
q = q(:)';
n = robot.n;
T = robot.base;  if isobject(T), T = T.T; end
O = zeros(3, n + 2);
Z = zeros(3, n + 1);
O(:,1) = T(1:3,4);
Z(:,1) = T(1:3,3);
for j = 1:n
    Aj = robot.links(j).A(q(j));
    if isobject(Aj), Aj = Aj.T; end
    T = T * Aj;
    O(:,j+1) = T(1:3,4);
    Z(:,j+1) = T(1:3,3);
end
Tt = robot.tool;  if isobject(Tt), Tt = Tt.T; end
T = T * Tt;
O(:,end) = T(1:3,4);

s = linspace(0, 1, n_por_eslabon + 1);
s = s(1:end-1);
P = []; idx = [];
for j = 2:n                       % segmento O_{j-1} -> O_j = eslabon j
    seg = O(:,j+1) - O(:,j);
    if norm(seg) < 1e-6, continue; end
    P   = [P, O(:,j) + seg * s];            %#ok<AGROW>
    idx = [idx, j * ones(1, numel(s))];     %#ok<AGROW>
end
P   = [P, O(:,n+1)];               % brida
idx = [idx, n];
end
