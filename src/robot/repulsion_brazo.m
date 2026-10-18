function [tau_rep, d_min] = repulsion_brazo(robot, q, obstaculos, t, p)
%REPULSION_BRAZO Par de repulsion para que el CUERPO del brazo evite obstaculos.
%
%   [tau_rep, d_min] = repulsion_brazo(robot, q, obstaculos, t, p)
%
%   La modulacion del DS solo protege el efector. Para el resto del brazo
%   se usa un campo de repulsion sobre puntos de los eslabones:
%       d_i  = distancia del punto i a la superficie - radio del eslabon
%       F_i  = k_rep (d0 - d_i) n_i      si d_i < d0   (0 si no)
%       tau  = sum_i J_i(q)' F_i
%   J_i es el jacobiano de posicion del punto i:
%       J_i(:,k) = z_{k-1} x (p_i - o_{k-1})   para k <= eslabon(i)
%   El controlador proyecta este par en el ESPACIO NULO de la tarea, de modo
%   que aprovecha la redundancia (7 GDL) sin alterar el movimiento del
%   efector que impone el DS.
%
%   p: k_rep [N/m], d0 [m] (distancia de influencia), radio_eslabon [m]

n = robot.n;
tau_rep = zeros(n,1);
d_min = inf;
if isempty(obstaculos), return; end

[P, O, idx, Z] = puntos_brazo(robot, q, 4);
for k = 1:numel(obstaculos)
    [~, nrm, d] = gamma_obstaculo(P, obstaculos(k), t, false);
    d = d - p.radio_eslabon;
    d_min = min(d_min, min(d));
    activos = find(d < p.d0);
    for i = activos
        F  = p.k_rep * (p.d0 - d(i)) * nrm(:,i);
        Ji = zeros(3, n);
        for j = 1:idx(i)
            Ji(:,j) = cross(Z(:,j), P(:,i) - O(:,j));
        end
        tau_rep = tau_rep + Ji' * F;
    end
end
end
