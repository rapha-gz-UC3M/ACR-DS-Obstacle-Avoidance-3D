function [tau_rep, d_min] = repulsion_brazo(robot, q, obstaculos, t, p)
%REPULSION_BRAZO Repulsion torque so that the arm BODY avoids obstacles.
%
%   [tau_rep, d_min] = repulsion_brazo(robot, q, obstaculos, t, p)
%
%   The DS modulation only protects the end effector. For the rest of the
%   arm a repulsion field on points of the links is used:
%       d_i  = distance from point i to the surface - link radius
%       F_i  = k_rep (d0 - d_i) n_i      if d_i < d0   (0 otherwise)
%       tau  = sum_i J_i(q)' F_i
%   J_i is the position Jacobian of point i:
%       J_i(:,k) = z_{k-1} x (p_i - o_{k-1})   for k <= link(i)
%   The controller projects this torque onto the NULL SPACE of the task, so
%   it exploits the redundancy (7 DOF) without altering the end-effector
%   motion imposed by the DS.
%
%   p: k_rep [N/m], d0 [m] (influence distance), radio_eslabon [m]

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
