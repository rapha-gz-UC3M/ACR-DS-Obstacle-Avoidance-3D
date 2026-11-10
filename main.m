%% ========================================================================
%  LAB FINAL WORK: 3D Obstacle Avoidance and Control using Dynamical Systems
%  Arquitecturas de Control de Robots - UC3M
% =========================================================================
%  Reproduce TODAS las simulaciones de la memoria. Correspondencia con el
%  enunciado (ver README.md para el detalle):
%
%   OBLIGATORIO
%   2.1 DS autonomo en R3 + estabilidad de Lyapunov ..... secciones 3 y 5 (fig2)
%   2.2 Obstaculo 3D: Gamma(x), n(x), base [n e1 e2] .... gamma_obstaculo, ds_modulado
%   2.3 Matriz de modulacion M = E D E^-1 ............... ds_modulado
%       (OEM y CEM con punto de referencia, ejercicio 2) . seccion 7b (fig5)
%   2.4 Escena 3D con >= 5 trayectorias (arriba, abajo,
%       lados) ........................................... seccion 6 (fig3a, fig3b)
%       Control del brazo q_dot = J^# x_dot_mod .......... seccion 10 (E0-E3)
%   EXTRAS
%   L1 Varios obstaculos (interpolacion ponderada) ...... fig4, E1, E3, E4
%      Obstaculo dinamico (traslacion + rotacion) ....... E2
%      Obstaculo movido con las flechas (tiempo real) ... seccion 10b
%   L2 Saturacion de velocidad (limites reales LWR) ..... ds_modulado, E0-E4
%      Geometrias no esfericas (caja, capsula, concavo
%      por composicion de elipsoides) ................... fig4, E3
%   L3 Evitacion con todo el brazo (espacio nulo) ....... E1-E4
%      Control en SE(3) (DS de orientacion) ............. E0-E4
%      (+) Control pasivo con dinamica y perturbacion ... E4
%
%  Ejecutar por secciones (Ctrl+Enter) o entero (F5).
%  Las figuras, videos y modelos .glb se guardan en ./resultados
%  Organizacion del codigo: ver README.md (src/ds, src/obstaculos,
%  src/robot, src/control, src/visualizacion)
% =========================================================================
clear; close all; clc;

%% 0) Rutas
% setup_paths anade src/ y el paquete de la practica (third_party/) al path
addpath(fileparts(mfilename('fullpath')));
dirs = setup_paths();
dir_res    = dirs.resultados;
ds_opt_dir = dirs.ds_opt;
rng(1);   % reproducibilidad (PC-GMM usa un muestreador de Gibbs)

%% 1) OPCIONES PRINCIPALES ------------------------------------------------
DS_TIPO       = 'lpvds';  % 'lpvds' : DS no lineal aprendido de demostraciones
                          % 'lineal': x_dot = A (x - x*), A + A' < 0
APRENDER_DS   = true;     % (lpvds) true: PC-GMM + P-QLF; false: modelo pre-aprendido
DATASET       = '3D_viapoint_3.mat';
TRAYECTORIAS  = [1 3 5 7 9];  % demostraciones usadas para aprender
SUBMUESTREO   = 4;            % 100 Hz -> 25 Hz
ESCENARIOS    = [0 1 2 3 4];  % simulaciones del brazo (ver seccion 10)
ANIMAR        = true;         % animacion 3D con robot.plot/animate
ESTILO_ROBOT  = 'toolbox';    % animacion: 'toolbox' (robot.plot) o 'solido' (cilindros 3D)
INTERACTIVO   = true;         % tras cada animacion: visor 3D (girar camara, pausa, barra de tiempo)
EXPORTAR_GLB  = true;         % guarda cada escenario como modelo 3D animado (.glb + visor .html)
GUARDAR_VIDEO = true;        % graba un .mp4 de cada animacion (para el video)
E2_TECLADO    = true;         % E2 en tiempo real: el obstaculo movil se mueve con las FLECHAS
V_MAX         = 0.5;          % saturacion |x_dot| <= V_MAX [m/s] (conserva la direccion)
METODO_MOD    = 'CEM';        % matriz de modulacion: 'CEM' (punto de referencia, ejercicio 2)
                              %                       'OEM' (ortogonal, Khansari 2012)
OPC_MOD       = struct('metodo', METODO_MOD, 'peso_pot', 2);

%% 2) DEMOSTRACIONES -------------------------------------------------------
[Data, Data_sh, att_demo, x0_demo] = load_3D_demos(ds_opt_dir, DATASET, TRAYECTORIAS, SUBMUESTREO);
Xi = Data(1:3,:);  Xi_dot = Data(4:6,:);
fprintf('Demostraciones: %d puntos de %d trayectorias\n', size(Data,2), numel(TRAYECTORIAS));

%% 3) DS AUTONOMO x_dot = f(x) EN R3 (requisito 2.1) ------------------------
%   LPV-DS:  f(x) = sum_k gamma_k(x) (A_k x + b_k)
%     gamma_k(x): probabilidad a posteriori de la gaussiana k (PC-GMM)
%     Restricciones (P-QLF): A_k' P + P A_k < Q_k < 0,  b_k = -A_k x*
%   Lineal:  f(x) = A (x - x*)
model = [];
if strcmp(DS_TIPO, 'lineal')
    model = crear_ds_lineal(att_demo);
    model.x0_all = x0_demo;
    model.origen = 'lineal';
else
    if APRENDER_DS
        try
            opts = struct('gmm_type', 0, 'samplerIter', 40, 'constr_type', 2);
            model = learn_lpvds_3D(Data, Data_sh, att_demo, opts);
            model.x0_all = x0_demo;
            model.origen = 'aprendido (PC-GMM + P-QLF)';
        catch err
            warning('No se ha podido aprender el DS (%s).\nSe usa el modelo pre-aprendido.', err.message);
            model = [];
        end
    end
    if isempty(model)
        S = load(fullfile(ds_opt_dir, 'models', '3D-Via-point', '3D-Via-point_pqlf_2.mat'));
        model = struct('ds_gmm', S.ds_gmm, 'A_k', S.A_k, 'b_k', S.b_k, 'P', S.P_est, ...
                       'att', S.att, 'constr_type', S.constr_type, 'x0_all', S.x0_all);
        model.f = @(x) lpv_ds(x, model.ds_gmm, model.A_k, model.b_k);
        model.origen = 'pre-aprendido (ds-opt/models, P-QLF)';
    end
end
att = model.att;
f   = model.f;
fprintf('DS %s con K = %d componentes\n', model.origen, numel(model.ds_gmm.Priors));

pred = f(Xi);
rmse = sqrt(mean(sum((pred - Xi_dot).^2, 1)));
cos_sim = mean(sum(pred.*Xi_dot,1) ./ max(sqrt(sum(pred.^2,1)).*sqrt(sum(Xi_dot.^2,1)), eps));
fprintf('Demostraciones: RMSE de velocidad = %.3f m/s, similitud coseno media = %.2f\n', rmse, cos_sim);

% Trayectoria nominal (DS sin obstaculos) desde el primer punto inicial
x0 = model.x0_all(:,1);
ds_nominal = @(x,t) ds_modulado(x, t, f, [], V_MAX);
[X_nom, t_nom] = integrar_ds(ds_nominal, x0, 0.005, 40, att, 0.005);
s_arc = [0 cumsum(sqrt(sum(diff(X_nom,1,2).^2,1)))];
s_arc = s_arc / s_arc(end);
punto  = @(frac) X_nom(:, find(s_arc >= frac, 1));     % punto al frac % del recorrido
tiempo = @(frac) t_nom(find(s_arc >= frac, 1));

lims = [min(Xi,[],2) - 0.10, max(Xi,[],2) + 0.10];     % caja de trabajo

%% 4) FIGURA 1: demostraciones, GMM y DS aprendido ------------------------
figure('Name', 'DS aprendido', 'Color', 'w', 'Position', [60 60 1000 700]); hold on; grid on;
plot3(Xi(1,:), Xi(2,:), Xi(3,:), '.', 'Color', [0.6 0.6 0.6], 'MarkerSize', 5);
if numel(model.ds_gmm.Priors) > 1, dibujar_gmm3D(model.ds_gmm); end
rng(2);
for i = 1:25
    xs = lims(:,1) + rand(3,1) .* (lims(:,2) - lims(:,1));
    Xs = integrar_ds(ds_nominal, xs, 0.01, 30, att, 0.005);
    plot3(Xs(1,:), Xs(2,:), Xs(3,:), '-', 'Color', [0.45 0.6 0.95], 'LineWidth', 0.8);
end
plot3(X_nom(1,:), X_nom(2,:), X_nom(3,:), 'k-', 'LineWidth', 2.5);
plot3(att(1), att(2), att(3), 'kp', 'MarkerSize', 16, 'MarkerFaceColor', 'y');
axis equal; axis([lims(1,:) lims(2,:) lims(3,:)]); view(-150, 25);
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
title(sprintf('DS %s: K = %d', model.origen, numel(model.ds_gmm.Priors)));
camlight headlight; lighting gouraud;
guardar_figura(gcf, fullfile(dir_res, 'fig1_ds.png'));

%% 5) FIGURA 2: ESTABILIDAD DE LYAPUNOV (requisito 2.1) ---------------------
%   Analitica: A_k'P + P A_k < 0 para todo k  ->  V_dot < 0
%   Empirica : V(x(t)) y V_dot a lo largo de trayectorias + Montecarlo
est = analizar_estabilidad(model, lims, V_MAX, 8);
guardar_figura(est.fig, fullfile(dir_res, 'fig2_lyapunov.png'));

%% 6) FIGURA 3: UN ELIPSOIDE Y >= 5 TRAYECTORIAS (requisitos 2.2-2.4) -------
%   Elipsoide (Gamma = sum (xt_i/a_i)^2) sobre la trayectoria nominal y 8
%   puntos iniciales ENCIMA, DEBAJO y a los LADOS, detras del obstaculo.
c_el = punto(0.50);
obs_elipsoide = crear_obstaculo(c_el, [0.09; 0.06; 0.05], 'R', rotz(pi/6), ...
    'margen', 0.02, 'nombre', 'elipsoide', 'color', [0.85 0.33 0.10]);
[x0_al, etq_al] = puntos_alrededor(c_el, att, 0.22, 0.12);
figura_trayectorias(f, att, obs_elipsoide, x0_al, etq_al, V_MAX, ...
    sprintf('Elipsoide - DS %s', model.origen), OPC_MOD);
guardar_figura(gcf, fullfile(dir_res, 'fig3a_elipsoide_ds.png'));
% Mismo caso con un DS lineal (flujo recto: el efecto de M(x) se ve claro)
model_lin = crear_ds_lineal(att);
figura_trayectorias(model_lin.f, att, obs_elipsoide, x0_al, etq_al, V_MAX, ...
    'Elipsoide - DS lineal', OPC_MOD);
guardar_figura(gcf, fullfile(dir_res, 'fig3b_elipsoide_ds_lineal.png'));

%% 7) FIGURA 4: VARIOS OBSTACULOS Y GEOMETRIAS NO ESFERICAS (extras L1, L2)
%   - capsula (segmento + radio)
%   - obstaculo CONCAVO en L por composicion de dos superelipsoides, con el
%     punto de referencia en la zona comun de las dos partes (la L es
%     "star-shaped" respecto a el, condicion de la CEM)
%   Los dos obstaculos se combinan con la interpolacion ponderada.
c_cap = punto(0.30);
obs_capsula = crear_obstaculo(c_cap, [], 'tipo', 'capsula', ...
    'extremos', [-0.10 0.10; -0.03 0.03; 0 0], 'radio', 0.045, ...
    'margen', 0.02, 'nombre', 'capsula', 'color', [0.20 0.60 0.40]);
c_L = punto(0.72);
partes_L(1) = crear_obstaculo([0; 0; 0],        [0.10; 0.035; 0.05], 'potencia', 2);
partes_L(2) = crear_obstaculo([0.065; 0.08; 0], [0.035; 0.08; 0.05], 'potencia', 2);
obs_L = crear_obstaculo(c_L, [], 'tipo', 'compuesto', 'partes', partes_L, ...
    'referencia', [0.065; 0.017; 0], ...
    'margen', 0.02, 'nombre', 'L concava', 'color', [0.30 0.45 0.80]);
[x0_c, etq_c] = puntos_alrededor(c_cap, att, 0.15, 0.10);
figura_trayectorias(f, att, [obs_capsula, obs_L], x0_c, etq_c, V_MAX, ...
    'Capsula + obstaculo concavo (composicion de elipsoides)', OPC_MOD);
guardar_figura(gcf, fullfile(dir_res, 'fig4_formas_complejas.png'));

%% 7b) FIGURA 5: OEM vs CEM (sesion "Obstacle Avoidance applied to DS") ------
%   Elipsoide delgado y perpendicular al flujo, DS lineal f = -(x - x*) como
%   en el ejercicio 2 y 25 puntos iniciales detras del obstaculo.
%   OEM (E = [n e1 e2]) crea minimos locales en la cara plana; CEM
%   (E = [r e1 e2]) converge en todos los casos.
u_ = (x0 - att) / norm(x0 - att);
v_ = cross(u_, [0;0;1]);  v_ = v_ / norm(v_);  w_ = cross(u_, v_);
obs_fino = crear_obstaculo(att + 0.30*u_, [0.03; 0.14; 0.10], 'R', [u_ v_ w_], ...
    'margen', 0.02, 'nombre', 'elipsoide fino', 'color', [0.62 0.36 0.36]);
[a_, b_] = meshgrid(linspace(-0.12, 0.12, 5), linspace(-0.09, 0.09, 5));
X0_oc = repmat(att + 0.55*u_, 1, 25) + v_*a_(:)' + w_*b_(:)';
f_radial = @(x) -(x - repmat(att, 1, size(x,2)));
fprintf('OEM vs CEM (DS lineal, elipsoide fino):\n');
figura_oem_cem(f_radial, att, obs_fino, X0_oc, V_MAX, 30);
guardar_figura(gcf, fullfile(dir_res, 'fig5_oem_vs_cem.png'));

%% 8) ESCENA DEL ROBOT: objetos sobre la mesa --------------------------------
%   Todos los obstaculos del robot se apoyan en la mesa (z = Z_MESA) y
%   sobresalen 3 cm sobre la trayectoria nominal: la pinza solo puede pasar
%   por encima o por los lados (nunca por debajo, lo que haria atravesar el
%   objeto con el vastago vertical de la herramienta).
MARGEN    = 0.06;   % margen de seguridad de la pinza [m] (~ radio de la brida)
Z_MESA    = 0.15;   % [m]
SOBRESALE = 0.03;   % [m]
en_mesa_c = @(pt) [pt(1); pt(2); (pt(3) + SOBRESALE + Z_MESA)/2];   % centro
en_mesa_h = @(pt) (pt(3) + SOBRESALE - Z_MESA)/2;                    % semialtura

% E0, E1, E4: cilindro + caja (varios obstaculos)
p1 = punto(0.28);
obs_cilindro = crear_obstaculo(en_mesa_c(p1), [0.05; 0.05; en_mesa_h(p1)], ...
    'potencia', [1; 1; 4], 'margen', MARGEN, 'nombre', 'cilindro', 'color', [0.85 0.33 0.10]);
p2 = punto(0.70);
obs_caja = crear_obstaculo(en_mesa_c(p2), [0.06; 0.06; en_mesa_h(p2)], ...
    'potencia', [2; 2; 4], 'margen', MARGEN, 'nombre', 'caja', 'color', [0.30 0.45 0.80]);
obs_estaticos = [obs_cilindro, obs_caja];

% E2: caja que va y viene por la mesa (trayectoria x_obs(t) continua) y a la
% vez gira sobre su eje vertical, cruzando la trayectoria justo cuando
% pasaria la pinza (como los obstaculos con xd y w del ejercicio 2)
p3 = punto(0.50);
obs_movil = crear_obstaculo(en_mesa_c(p3), [0.05; 0.05; en_mesa_h(p3)], 'potencia', [2; 2; 4], ...
    'margen', MARGEN, 'mov', @(t) mov_oscilante(t, en_mesa_c(p3), [0.12; 0; 0], 5, tiempo(0.50)), ...
    'w', [0; 0; 0.6], 'nombre', 'caja movil', 'color', [0.60 0.20 0.60]);

% E3: capsula inclinada (apoyada en la mesa) + pared en L concava
p4 = punto(0.30);
obs_cap_mesa = crear_obstaculo([p4(1:2); Z_MESA], [], 'tipo', 'capsula', ...
    'extremos', [-0.08 0.02; 0 0; 0 p4(3) + SOBRESALE - Z_MESA - 0.045], 'radio', 0.045, ...
    'margen', MARGEN, 'nombre', 'capsula', 'color', [0.20 0.60 0.40]);
p5 = punto(0.70);
hL = en_mesa_h(p5);
partes_Lm(1) = crear_obstaculo([0; 0; 0],        [0.08; 0.03; hL], 'potencia', [2; 2; 4]);
partes_Lm(2) = crear_obstaculo([0.05; 0.07; 0],  [0.03; 0.07; hL], 'potencia', [2; 2; 4]);
obs_L_mesa = crear_obstaculo(en_mesa_c(p5), [], 'tipo', 'compuesto', 'partes', partes_Lm, ...
    'referencia', [0.05; 0.015; 0], ...
    'margen', MARGEN, 'nombre', 'pared en L', 'color', [0.30 0.45 0.80]);

%% 9) ROBOT Y CONTROLADORES ---------------------------------------------------
[robot, lim] = crear_robot_lwr(0.5);   % LWR 7 GDL, pinza de 0.5 kg y 10 cm

p = struct();
p.T_max  = 25;          % [s]
p.tol    = 0.005;       % llegada al atractor [m]
p.tol_ori = 0.02;       % llegada a la orientacion objetivo [rad]
p.att    = att;
p.P_lyap = model.P;     % para registrar V(x) = (x-x*)'P(x-x*)
% Orientacion: la pinza empieza apuntando hacia abajo y el DS de
% orientacion la gira 90 grados sobre su eje durante el movimiento
R_ini   = [1 0 0; 0 -1 0; 0 0 -1];
p.R_d   = R_ini * rotz(pi/2);
p.k_w   = 1.5;          % ganancia del DS de orientacion [1/s]
p.w_max = 1.0;          % saturacion de la velocidad angular [rad/s]
% Limites reales del LWR 4+
p.qd_max  = lim.qd_max;
p.tau_max = lim.tau_max;
% Espacio nulo: postura del codo + repulsion del cuerpo del brazo
p.q_rest = [0 -30 0 90 0 -60 0] * pi/180;
p.evitar_brazo  = true;
p.d0            = 0.10; % distancia de influencia [m]
p.radio_eslabon = 0.06; % [m]
% --- Control CINEMATICO (requisito 2.4): q_dot = J^# [x_dot_mod; w] + N q_dot_0
p.dt_cin     = 0.01;    % [s]
p.lambda_dls = 0.02;    % amortiguamiento de la pseudo-inversa
p.Kn_cin     = 0.5;     % postura preferida [1/s]
p.k_rep_cin  = 10;      % repulsion del brazo (velocidad)
p.a_max      = 1.5;     % aceleracion cartesiana maxima [m/s^2] (suaviza los cambios de velocidad)
p.alfa_max   = 3.0;     % aceleracion angular maxima [rad/s^2]
% --- Control PASIVO con dinamica (extra, E4)
p.dt      = 0.003;      % [s]
p.lambda1 = 100;        % amortiguamiento a lo largo del flujo [N s/m]
p.lambda2 = 150;        % amortiguamiento perpendicular       [N s/m]
p.Do      = 10;         % amortiguamiento de orientacion [N m s/rad]
p.Kn      = 5;          % postura (espacio nulo) [N m/rad]
p.Dn      = 1;          % [N m s/rad]
p.k_rep   = 300;        % repulsion del brazo [N/m]
p.F_ext   = @(t) zeros(3,1);

% Configuracion inicial por cinematica inversa (pinza hacia abajo)
[q0, ok] = ik_dls(robot, x0, R_ini, p.q_rest, p.q_rest);
if ~ok, warning('La cinematica inversa del punto inicial no ha convergido del todo.'); end

%% 10) ESCENARIOS DEL BRAZO ----------------------------------------------------
sin_F = @(t) zeros(3,1);
F_push = [0; 0; -25];                     % empujon de 25 N hacia abajo, 0.3 s
esc = struct('id', {}, 'nombre', {}, 'obs', {}, 'modular', {}, 'control', {}, 'F_ext', {});
esc(end+1) = struct('id', 0, 'nombre', 'E0 - DS sin modulacion', ...
    'obs', obs_estaticos, 'modular', false, 'control', 'cinematico', 'F_ext', sin_F);
esc(end+1) = struct('id', 1, 'nombre', 'E1 - Varios obstaculos estaticos', ...
    'obs', obs_estaticos, 'modular', true, 'control', 'cinematico', 'F_ext', sin_F);
esc(end+1) = struct('id', 2, 'nombre', 'E2 - Obstaculo dinamico', ...
    'obs', obs_movil, 'modular', true, 'control', 'cinematico', 'F_ext', sin_F);
esc(end+1) = struct('id', 3, 'nombre', 'E3 - Capsula y pared concava', ...
    'obs', [obs_cap_mesa, obs_L_mesa], 'modular', true, 'control', 'cinematico', 'F_ext', sin_F);
esc(end+1) = struct('id', 4, 'nombre', 'E4 - Control pasivo + perturbacion', ...
    'obs', obs_estaticos, 'modular', true, 'control', 'pasivo', ...
    'F_ext', @(t) F_push * (t >= 0.8 && t < 1.1));

resultados = {};
for e = esc(ismember([esc.id], ESCENARIOS))
    fprintf('\n=== %s (control %s) ===\n', e.nombre, e.control);
    if e.modular
        ds_fun = @(x,t) ds_modulado(x, t, f, e.obs, V_MAX, OPC_MOD);
    else
        ds_fun = @(x,t) ds_modulado(x, t, f, [], V_MAX);
    end
    pe = p;
    pe.F_ext = e.F_ext;
    pe.evitar_brazo = p.evitar_brazo && e.modular;
    if strcmp(e.control, 'cinematico')
        pe.dt = p.dt_cin;
        res = simular_robot_cinematico(robot, ds_fun, q0, e.obs, pe);
    else
        res = simular_robot_ds(robot, ds_fun, q0, e.obs, pe);
    end
    res.nombre = e.nombre;
    fprintf('  t = %.2f s simulados en %.1f s de calculo | convergido: %d\n', ...
        res.t(end), res.tiempo_calculo, res.convergido);
    fprintf('  holgura minima pinza: %s cm | brazo: %s cm\n', ...
        mat2str(100*min(res.dist_ee,[],2)', 3), mat2str(100*min(res.dist_arm,[],2)', 3));

    graficas_escenario(robot, res, X_nom, att, e.nombre);
    guardar_figura(gcf, fullfile(dir_res, sprintf('fig_E%d.png', e.id)));
    if EXPORTAR_GLB
        exportar_glb(fullfile(dir_res, sprintf('anim_E%d.glb', e.id)), robot, res, att, Z_MESA, X_nom, true);
    end
    if ANIMAR
        video = '';
        if GUARDAR_VIDEO, video = fullfile(dir_res, sprintf('anim_E%d.mp4', e.id)); end
        animar_simulacion(robot, res, att, e.nombre, video, ESTILO_ROBOT, Z_MESA, INTERACTIVO);
    end
    resultados{end+1} = res; %#ok<SAGROW>
end

%% 10b) E2 INTERACTIVO: mover el obstaculo con las flechas ---------------------
%   Mismo controlador que E2 (DS modulado + q_dot = J^# x_dot_mod), pero la
%   velocidad del obstaculo la decide el usuario en tiempo real.
%   Flechas: mover | A/D, W/S: camara | Espacio: pausa | R: reiniciar | Q: salir
if E2_TECLADO
    fprintf('\n=== E2 interactivo: haz clic en la figura y usa las flechas (Q para salir) ===\n');
    pe = p;  pe.dt = p.dt_cin;
    ri = simulacion_interactiva(robot, f, q0, obs_movil, pe, V_MAX, OPC_MOD, Z_MESA);
    if numel(ri.t) > 1
        figure('Name', 'E2 interactivo', 'Color', 'w', 'Position', [100 100 900 500]);
        subplot(2,1,1); plot(ri.t, 100*ri.dist_ee, 'b-', ri.t, 100*ri.dist_arm, 'r-', 'LineWidth', 1.5);
        hold on; plot(ri.t([1 end]), [0 0], 'k--'); grid on;
        ylabel('holgura [cm]'); legend('pinza', 'brazo', 'Location', 'best');
        title('E2 interactivo: holgura con el obstaculo movido a mano');
        subplot(2,1,2); plot(ri.t, sqrt(sum(ri.xd.^2,1)), 'b-', 'LineWidth', 1.5); grid on;
        xlabel('t [s]'); ylabel('|x_{dot}| [m/s]');
        guardar_figura(gcf, fullfile(dir_res, 'fig_E2_interactivo.png'));
        fprintf('  holgura minima: pinza %.1f cm | brazo %.1f cm\n', ...
            100*min(ri.dist_ee(:)), 100*min(ri.dist_arm(:)));
    end
end

%% 11) TABLA RESUMEN -----------------------------------------------------------
fprintf('\n%-36s %5s %6s %10s %10s %9s %8s\n', 'Escenario', 'conv', 't [s]', ...
    'pinza[cm]', 'brazo[cm]', 'ori[deg]', 'sat[%]');
for i = 1:numel(resultados)
    r = resultados{i};
    fprintf('%-36s %5d %6.2f %10.1f %10.1f %9.2f %8.1f\n', r.nombre, r.convergido, r.t(end), ...
        100*min(r.dist_ee(:)), 100*min(r.dist_arm(:)), ...
        norm(r.e_o(:,end))*180/pi, 100*mean(r.sat));
end
p_guardado = rmfield(p, 'F_ext');                 % sin function handles
modelo_guardado = rmfield(model, 'f');
if ~isempty(resultados)
    estabilidad = rmfield(est, 'fig');
    save(fullfile(dir_res, 'resultados.mat'), 'resultados', 'modelo_guardado', 'p_guardado', 'X_nom', 'estabilidad', '-v7');
end
fprintf('\nFiguras y datos guardados en %s\n', dir_res);
