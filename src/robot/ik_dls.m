function [q, ok] = ik_dls(robot, x_d, R_d, q_ini, q_pref)
%IK_DLS Cinematica inversa numerica por minimos cuadrados amortiguados.
%
%   [q, ok] = ik_dls(robot, x_d, R_d, q_ini, q_pref)
%
%   Itera  dq = J'(J J' + lambda^2 I)^-1 e  + (I - J# J) k (q_pref - q)
%   con e = [error de posicion; error de orientacion]. El termino de
%   espacio nulo lleva el codo a una postura preferida (robot redundante).
%   Solo usa fkine/jacob0 de la toolbox (no necesita Optimization Toolbox).

if nargin < 5, q_pref = q_ini; end
q = q_ini(:)';
lambda = 0.05;
ok = false;
for it = 1:500
    T = robot.fkine(q); if isobject(T), T = T.T; end
    e = [x_d - T(1:3,4); error_orientacion(R_d, T(1:3,1:3))];
    if norm(e(1:3)) < 1e-5 && norm(e(4:6)) < 1e-4
        ok = true; break
    end
    J  = robot.jacob0(q);
    Jp = J' / (J*J' + lambda^2*eye(6));       % pseudo-inversa amortiguada
    N  = eye(robot.n) - pinv(J)*J;            % proyector exacto al espacio nulo
    dq = Jp*e + N * 0.2*(q_pref(:) - q(:));
    q  = q + dq';
    % respetar limites articulares
    ql = robot.qlim;
    q  = min(max(q, ql(:,1)' + 1e-3), ql(:,2)' - 1e-3);
end
end
