function [tau, dbg] = controlador_pasivo_ds(robot, q, qd, x, xd, R, J, f_des, tau_comp, p, tau_rep)
%CONTROLADOR_PASIVO_DS Control de impedancia pasivo guiado por un DS
%   (Kronander & Billard, 2016) para un brazo redundante de 7 GDL.
%
%   tau = J_p' F  +  J_o' M_o  +  N' tau_0  +  tau_comp
%
%   1) Traslacion (el DS manda):
%        F = -D(x) ( x_dot - f(x) )
%        D(x) = Q diag(lambda_1, lambda_2, lambda_2) Q'
%      donde la primera columna de Q es f(x)/|f(x)|. lambda_1 amortigua el
%      error a lo largo del flujo deseado y lambda_2 en las direcciones
%      perpendiculares (rigidez aparente frente a empujones laterales).
%      No hay termino de rigidez hacia una trayectoria: si el robot es
%      perturbado, el DS da la nueva velocidad deseada desde donde este
%      (re-planificacion instantanea) y el sistema es pasivo.
%
%   2) Orientacion: DS en SO(3) (ds_orientacion) + amortiguamiento pasivo
%        w_des = k_w log(R_d R')^v ,     M_o = D_o (w_des - w)
%
%   3) Espacio nulo (1 GDL redundante -> postura del codo):
%        tau_0 = -K_n (q - q_rest) - D_n qd + tau_rep,   N = I - J' (J^#)'
%      tau_rep (opcional) es la repulsion del cuerpo del brazo respecto a
%      los obstaculos (repulsion_brazo). Al proyectarla con N no modifica
%      la fuerza en el efector.
%
%   4) Compensacion del modelo:  tau_comp = g(q) + C(q,qd) qd (+ friccion)
%      calculada con robot.rne (Newton-Euler de la Robotics Toolbox).
%
%   p: struct con lambda1, lambda2, Do, k_w, w_max, Kn, Dn, q_rest, R_d

if nargin < 11 || isempty(tau_rep), tau_rep = zeros(numel(q),1); end
q  = q(:);  qd = qd(:);
n  = numel(q);
Jp = J(1:3,:);
Jo = J(4:6,:);
w  = Jo * qd;

%% 1) Fuerza de traslacion (DS pasivo)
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

%% 2) Orientacion
e_o   = error_orientacion(p.R_d, R);
w_des = ds_orientacion(R, p.R_d, p.k_w, p.w_max);
Mo    = p.Do * (w_des - w);

%% 3) Espacio nulo
Jpinv = pinv(J);
N     = eye(n) - J' * Jpinv';
tau0  = -p.Kn * (q - p.q_rest(:)) - p.Dn * qd + tau_rep(:);

%% Par total
tau_task = Jp' * F + Jo' * Mo;
tau_null = N * tau0;
tau = tau_task + tau_null + tau_comp(:);

dbg.F = F;
dbg.D = D;
dbg.e_o = e_o;
dbg.tau_task = tau_task;
dbg.tau_null = tau_null;
end
