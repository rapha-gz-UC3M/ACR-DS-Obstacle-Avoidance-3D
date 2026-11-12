function [tau, dbg] = controlador_pasivo_ds(robot, q, qd, x, xd, R, J, f_des, tau_comp, p, tau_rep)
%CONTROLADOR_PASIVO_DS Passive impedance control driven by a DS
%   (Kronander & Billard, 2016) for a redundant 7-DOF arm.
%
%   tau = J_p' F  +  J_o' M_o  +  N' tau_0  +  tau_comp
%
%   1) Translation (the DS is in charge):
%        F = -D(x) ( x_dot - f(x) )
%        D(x) = Q diag(lambda_1, lambda_2, lambda_2) Q'
%      where the first column of Q is f(x)/|f(x)|. lambda_1 damps the
%      error along the desired flow and lambda_2 the perpendicular
%      directions (apparent stiffness against lateral pushes).
%      There is no stiffness term towards a trajectory: if the robot is
%      disturbed, the DS gives the new desired velocity from wherever it
%      is (instantaneous replanning) and the system is passive.
%
%   2) Orientation: DS on SO(3) (ds_orientacion) + passive damping
%        w_des = k_w log(R_d R')^v ,     M_o = D_o (w_des - w)
%
%   3) Null space (1 redundant DOF -> elbow posture):
%        tau_0 = -K_n (q - q_rest) - D_n qd + tau_rep,   N = I - J' (J^#)'
%      tau_rep (optional) is the repulsion of the arm body from the
%      obstacles (repulsion_brazo). Projected with N, it does not change
%      the force at the end effector.
%
%   4) Model compensation:  tau_comp = g(q) + C(q,qd) qd (+ friction)
%      computed with robot.rne (Newton-Euler from the Robotics Toolbox).
%
%   p: struct with lambda1, lambda2, Do, k_w, w_max, Kn, Dn, q_rest, R_d

if nargin < 11 || isempty(tau_rep), tau_rep = zeros(numel(q),1); end
q  = q(:);  qd = qd(:);
n  = numel(q);
Jp = J(1:3,:);
Jo = J(4:6,:);
w  = Jo * qd;

%% 1) Translation force (passive DS)
nf = norm(f_des);
if nf > 1e-6
    e1 = f_des / nf;
    [~, i] = min(abs(e1)); v = zeros(3,1); v(i) = 1;
    e2 = cross(e1, v); e2 = e2 / norm(e2);
    e3 = cross(e1, e2);
    Q  = [e1 e2 e3];
    D  = Q * diag([p.lambda1 p.lambda2 p.lambda2]) * Q';
else
    D  = p.lambda1 * eye(3);
end
F = -D * (xd - f_des);

%% 2) Orientation
e_o   = error_orientacion(p.R_d, R);
w_des = ds_orientacion(R, p.R_d, p.k_w, p.w_max);
Mo    = p.Do * (w_des - w);

%% 3) Null space
Jpinv = pinv(J);
N     = eye(n) - J' * Jpinv';
tau0  = -p.Kn * (q - p.q_rest(:)) - p.Dn * qd + tau_rep(:);

%% Total torque
tau_task = Jp' * F + Jo' * Mo;
tau_null = N * tau0;
tau = tau_task + tau_null + tau_comp(:);

dbg.F = F;
dbg.D = D;
dbg.e_o = e_o;
dbg.tau_task = tau_task;
dbg.tau_null = tau_null;
end
