function res = simular_robot_ds(robot, ds_fun, q0, obstaculos, p)
%SIMULAR_ROBOT_DS Simulacion dinamica del brazo controlado por el DS modulado.
%
%   res = simular_robot_ds(robot, ds_fun, q0, obstaculos, p)
%
%   ds_fun     : @(x,t) -> [x_dot_deseada, info]   (p.ej. ds_modulado)
%   q0         : configuracion inicial (1x7)
%   obstaculos : array de obstaculos (solo para registrar distancias)
%   p          : parametros (ver main): dt, T_max, tol, att, P_lyap, F_ext,
%                y los del controlador (lambda1, lambda2, Ko, Do, Kn, Dn,
%                q_rest, R_d, evitar_brazo, k_rep, d0, radio_eslabon)
%
%   Bucle (cada dt):
%     1) Estado del efector: x = fkine(q), x_dot = J(q) qd
%     2) DS: f = ds_fun(x, t)
%     3) Control: tau = controlador_pasivo_ds(...) (+ repulsion del brazo
%        en el espacio nulo si p.evitar_brazo)
%     4) Perturbacion externa: tau_ext = J_p' F_ext(t)
%     5) Dinamica directa: qdd = robot.accel(q, qd, tau + tau_ext)
%     6) Integracion semi-implicita de Euler
%   Los pares se saturan con los limites reales del LWR (p.tau_max).

dt = p.dt;
Nmax = ceil(p.T_max / dt) + 1;
n = robot.n;
K = numel(obstaculos);

% Reserva de memoria para el registro
res.t      = zeros(1, Nmax);
res.q      = zeros(n, Nmax);
res.qd     = zeros(n, Nmax);
res.tau    = zeros(n, Nmax);
res.x      = zeros(3, Nmax);
res.xd     = zeros(3, Nmax);
res.f      = zeros(3, Nmax);   % velocidad deseada (DS modulado)
res.f_nom  = zeros(3, Nmax);   % velocidad del DS sin modular
res.F      = zeros(3, Nmax);
res.Fext   = zeros(3, Nmax);
res.e_o    = zeros(3, Nmax);
res.V      = zeros(1, Nmax);   % funcion de Lyapunov V = (x-x*)'P(x-x*)
res.dist_ee  = inf(K, Nmax);   % distancia efector - superficie real [m]
res.dist_arm = inf(K, Nmax);   % distancia brazo - superficie real [m]
res.Gamma_ee = inf(K, Nmax);

q  = q0(:)';
qd = zeros(1, n);
t  = 0;
k  = 0;
if ~isfield(p, 'F_ext') || isempty(p.F_ext), p.F_ext = @(t) zeros(3,1); end
if ~isfield(p, 'radio_eslabon'), p.radio_eslabon = 0.06; end
if ~isfield(p, 'evitar_brazo'),  p.evitar_brazo = false; end

tic_sim = tic;
while t <= p.T_max
    k = k + 1;

    % 1) Cinematica
    T  = robot.fkine(q);   if isobject(T), T = T.T; end
    x  = T(1:3,4);
    R  = T(1:3,1:3);
    J  = robot.jacob0(q);
    xd = J(1:3,:) * qd';

    % 2) DS (modulado por los obstaculos)
    [f_des, info] = ds_fun(x, t);

    % 3) Controlador
    tau_comp = robot.rne(q, qd, zeros(1,n));   % g(q) + C(q,qd)qd + friccion
    if p.evitar_brazo
        tau_rep = repulsion_brazo(robot, q, obstaculos, t, p);
    else
        tau_rep = zeros(n,1);
    end
    [tau, dbg] = controlador_pasivo_ds(robot, q, qd, x, xd, R, J, f_des, tau_comp, p, tau_rep);

    % Saturacion de par con los limites reales de los actuadores
    if isfield(p, 'tau_max') && ~isempty(p.tau_max)
        tau = max(min(tau, p.tau_max(:)), -p.tau_max(:));
    end

    % 4) Perturbacion externa en el efector
    Fext = p.F_ext(t);
    tau_ext = J(1:3,:)' * Fext;

    % Registro
    res.t(k) = t;  res.q(:,k) = q';  res.qd(:,k) = qd';  res.tau(:,k) = tau;
    res.x(:,k) = x;  res.xd(:,k) = xd;  res.f(:,k) = f_des;  res.f_nom(:,k) = info.f;
    res.F(:,k) = dbg.F;  res.Fext(:,k) = Fext;  res.e_o(:,k) = dbg.e_o;
    ex = x - p.att;
    res.V(k) = ex' * p.P_lyap * ex;
    if K > 0
        Pa = puntos_brazo(robot, q, 4);
        for j = 1:K
            [G, ~, dee] = gamma_obstaculo(x, obstaculos(j), t, false);
            [~, ~, dar] = gamma_obstaculo(Pa, obstaculos(j), t, false);
            res.Gamma_ee(j,k) = G;
            res.dist_ee(j,k)  = dee;
            res.dist_arm(j,k) = min(dar) - p.radio_eslabon;
        end
    end

    % Criterio de parada: en el atractor y casi parado
    if norm(ex) < p.tol && norm(xd) < 0.02 && norm(dbg.e_o) < p.tol_ori && t > 0.5
        break
    end

    % 5) Dinamica directa (Robotics Toolbox) y 6) integracion
    qdd = robot.accel(q, qd, (tau + tau_ext)');
    qd  = qd + dt * qdd(:)';
    q   = q  + dt * qd;
    t   = t + dt;
end

% Recortar el registro
campos = fieldnames(res);
for i = 1:numel(campos)
    res.(campos{i}) = res.(campos{i})(:, 1:k);
end
res.tiempo_calculo = toc(tic_sim);
res.convergido = norm(res.x(:,end) - p.att) < p.tol;
res.obstaculos = obstaculos;
res.control = 'pasivo';
res.sat = false(1, k);
if isfield(p, 'qd_max'), res.qd_max = p.qd_max(:); else, res.qd_max = inf(n,1); end
end
