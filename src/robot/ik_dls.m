function [q, ok] = ik_dls(robot, x_d, R_d, q_ini, q_pref)
%IK_DLS Numerical inverse kinematics by damped least squares.
%
%   [q, ok] = ik_dls(robot, x_d, R_d, q_ini, q_pref)
%
%   Iterates  dq = J'(J J' + lambda^2 I)^-1 e  + (I - J# J) k (q_pref - q)
%   with e = [position error; orientation error]. The null-space term
%   drives the elbow to a preferred posture (redundant robot).
%   Uses only fkine/jacob0 from the toolbox (no Optimization Toolbox needed).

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
    Jp = J' / (J*J' + lambda^2*eye(6));       % damped pseudo-inverse
    N  = eye(robot.n) - pinv(J)*J;            % exact null-space projector
    dq = Jp*e + N * 0.2*(q_pref(:) - q(:));
    q  = q + dq';
    % respect the joint limits
    ql = robot.qlim;
    q  = min(max(q, ql(:,1)' + 1e-3), ql(:,2)' - 1e-3);
end
end
