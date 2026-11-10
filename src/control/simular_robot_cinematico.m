function res = simular_robot_cinematico(robot, ds_fun, q0, obstaculos, p)
%SIMULAR_ROBOT_CINEMATICO Control cinematico del brazo con el DS (requisito 2.4).
%
%   res = simular_robot_cinematico(robot, ds_fun, q0, obstaculos, p)
%
%   El DS modulado actua como GENERADOR DE TRAYECTORIAS del efector y se
%   convierte en velocidades articulares por cinematica inversa diferencial:
%
%     q_dot = J^#(q) [ x_dot_mod ; w_des ]  +  (I - J^+ J) q_dot_0
%
%   - x_dot_mod : DS modulado (ds_fun)            -> traslacion
%   - w_des     : DS de orientacion (ds_orientacion) -> rotacion (SE(3))
%   - J^#       : pseudo-inversa amortiguada (robusta cerca de singularidades)
%   - q_dot_0   : tarea secundaria en el espacio nulo (1 GDL redundante):
%                 postura preferida + repulsion del cuerpo del brazo
%   - Saturacion con los limites REALES de velocidad articular del LWR 4+:
%     si alguna |q_dot_i| > q_dot_max_i se escala TODO el vector por el
%     mismo factor (se conserva la direccion del movimiento).
%
%   - Limite de ACELERACION cartesiana (p.a_max, opcional): la velocidad
%     comandada sigue a la del DS con |dv/dt| <= a_max, de modo que los
%     cambios bruscos del campo modulado al entrar en la zona de influencia
%     de un obstaculo (o cuando un obstaculo movil se acerca) se suavizan:
%         v_cmd(k) = v_cmd(k-1) + sat(v_DS - v_cmd(k-1), a_max dt)
%     (lo mismo para la velocidad angular con p.alfa_max).
%
%   p: dt, T_max, tol, tol_ori, att, P_lyap, R_d, k_w, w_max, qd_max,
%      lambda_dls, Kn_cin, q_rest, evitar_brazo, k_rep_cin, d0, radio_eslabon,
%      a_max [m/s^2] (inf = sin limite), alfa_max [rad/s^2]

dt = p.dt;
Nmax = ceil(p.T_max / dt) + 1;
n = robot.n;
K = numel(obstaculos);

res.t      = zeros(1, Nmax);
res.q      = zeros(n, Nmax);
res.qd     = zeros(n, Nmax);
res.tau    = zeros(n, Nmax);   % (no hay pares en el modo cinematico)
res.x      = zeros(3, Nmax);
res.xd     = zeros(3, Nmax);
res.f      = zeros(3, Nmax);
res.f_nom  = zeros(3, Nmax);
res.F      = zeros(3, Nmax);
res.Fext   = zeros(3, Nmax);
res.e_o    = zeros(3, Nmax);
res.V      = zeros(1, Nmax);
res.sat    = false(1, Nmax);   % saturacion articular activa
res.v_cmd  = zeros(3, Nmax);   % velocidad cartesiana comandada (tras limitar a)
res.dist_ee  = inf(K, Nmax);
res.dist_arm = inf(K, Nmax);
res.Gamma_ee = inf(K, Nmax);

q = q0(:)';
t = 0;  k = 0;
ql = robot.qlim;
p_rep = p;  p_rep.k_rep = p.k_rep_cin;
a_max = inf;     if isfield(p, 'a_max'),    a_max = p.a_max;    end
alfa_max = inf;  if isfield(p, 'alfa_max'), alfa_max = p.alfa_max; end
v_cmd = zeros(3,1);  w_cmd = zeros(3,1);     % el robot parte del reposo

tic_sim = tic;
while t <= p.T_max
    k = k + 1;
    T  = robot.fkine(q);   if isobject(T), T = T.T; end
    x  = T(1:3,4);
    R  = T(1:3,1:3);
    J  = robot.jacob0(q);

    % DS de posicion (modulado) y de orientacion
    [v_des, info] = ds_fun(x, t);
    [w_des, ~]    = ds_orientacion(R, p.R_d, p.k_w, p.w_max);
    v_cmd = limitar_cambio(v_cmd, v_des, a_max * dt);
    w_cmd = limitar_cambio(w_cmd, w_des, alfa_max * dt);

    % Cinematica inversa diferencial + espacio nulo
    Jdls = J' / (J*J' + p.lambda_dls^2 * eye(6));
    N    = eye(n) - pinv(J) * J;
    qd0  = -p.Kn_cin * (q(:) - p.q_rest(:));
    if p.evitar_brazo
        qd0 = qd0 + repulsion_brazo(robot, q, obstaculos, t, p_rep);
    end
    qd = Jdls * [v_cmd; w_cmd] + N * qd0;

    % Saturacion con los limites reales (conserva la direccion)
    s = max(abs(qd) ./ p.qd_max(:));
    if s > 1
        qd = qd / s;
        res.sat(k) = true;
    end

    % Registro
    ex = x - p.att;
    res.t(k) = t;  res.q(:,k) = q';  res.qd(:,k) = qd;
    res.x(:,k) = x;  res.xd(:,k) = J(1:3,:) * qd;
    res.f(:,k) = v_des;  res.f_nom(:,k) = info.f;  res.v_cmd(:,k) = v_cmd;
    res.e_o(:,k) = error_orientacion(p.R_d, R);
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

    if norm(ex) < p.tol && norm(res.e_o(:,k)) < p.tol_ori && t > 0.5
        break
    end

    % Integracion y limites articulares
    q = q + dt * qd';
    q = min(max(q, ql(:,1)'), ql(:,2)');
    t = t + dt;
end

campos = fieldnames(res);
for i = 1:numel(campos)
    res.(campos{i}) = res.(campos{i})(:, 1:k);
end
res.tiempo_calculo = toc(tic_sim);
res.convergido = norm(res.x(:,end) - p.att) < p.tol;
res.obstaculos = obstaculos;
res.control = 'cinematico';
res.qd_max = p.qd_max(:);
end

function v = limitar_cambio(v_ant, v_obj, dv_max)
% Avanza de v_ant hacia v_obj como mucho dv_max (en norma)
dv = v_obj - v_ant;
n = norm(dv);
if n > dv_max
    dv = dv * (dv_max / n);
end
v = v_ant + dv;
end
