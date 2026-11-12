%% ========================================================================
%  LAB FINAL WORK: 3D Obstacle Avoidance and Control using Dynamical Systems
%  Robot Control Architectures - UC3M
% =========================================================================
%  Reproduces ALL the simulations of the report. Mapping to the assignment
%  (see README.md for details):
%
%   MANDATORY
%   2.1 Autonomous DS in R3 + Lyapunov stability ........ sections 3 and 5 (fig2)
%   2.2 3D obstacle: Gamma(x), n(x), basis [n e1 e2] .... gamma_obstaculo, ds_modulado
%   2.3 Modulation matrix M = E D E^-1 .................. ds_modulado
%       (OEM and CEM with reference point, exercise 2) .. section 7b (fig5)
%   2.4 3D scene with >= 5 trajectories (above, below,
%       sides) ........................................... section 6 (fig3a, fig3b)
%       Arm control q_dot = J^# x_dot_mod ................ section 10 (E0-E3)
%   EXTRAS
%   L1 Multiple obstacles (weighted interpolation) ...... fig4, E1, E3, E4
%      Dynamic obstacle (translation + rotation) ........ E2
%      Obstacle moved with the arrow keys (real time) ... section 10b
%   L2 Velocity saturation (real LWR limits) ............ ds_modulado, E0-E4
%      Non-spherical geometries (box, capsule, concave
%      shape by composition of ellipsoids) .............. fig4, E3
%   L3 Whole-arm avoidance (null space) ................. E1-E4
%      SE(3) control (orientation DS) ................... E0-E4
%      (+) Passive control with dynamics and a push ..... E4
%
%  Run section by section (Ctrl+Enter) or as a whole (F5).
%  Figures, videos and .glb models are saved in ./resultados
%  Code organisation: see README.md (src/ds, src/obstaculos,
%  src/robot, src/control, src/visualizacion)
% =========================================================================
clear; close all; clc;

%% 0) Paths
% setup_paths adds src/ and the lab package (third_party/) to the path
addpath(fileparts(mfilename('fullpath')));
dirs = setup_paths();
dir_res    = dirs.resultados;
ds_opt_dir = dirs.ds_opt;
rng(1);   % reproducibility (PC-GMM uses a Gibbs sampler)

%% 1) MAIN OPTIONS ---------------------------------------------------------
DS_TIPO       = 'lpvds';  % 'lpvds' : nonlinear DS learned from demonstrations
                          % 'lineal': linear DS x_dot = A (x - x*), A + A' < 0
APRENDER_DS   = true;     % (lpvds) true: PC-GMM + P-QLF; false: pre-learned model
DATASET       = '3D_viapoint_3.mat';
TRAYECTORIAS  = [1 3 5 7 9];  % demonstrations used for learning
SUBMUESTREO   = 4;            % 100 Hz -> 25 Hz
ESCENARIOS    = [0 1 2 3 4];  % arm simulations (see section 10)
ANIMAR        = true;         % 3D animation with robot.plot/animate
ESTILO_ROBOT  = 'toolbox';    % animation: 'toolbox' (robot.plot) or 'solido' (solid 3D cylinders)
INTERACTIVO   = true;         % after each animation: 3D viewer (rotate camera, pause, time slider)
EXPORTAR_GLB  = true;         % save each scenario as an animated 3D model (.glb + .html viewer)
GUARDAR_VIDEO = true;        % record an .mp4 of each animation (for the video)
E2_TECLADO    = true;         % real-time E2: the moving obstacle is driven with the ARROW KEYS
V_MAX         = 0.5;          % saturation |x_dot| <= V_MAX [m/s] (direction is preserved)
METODO_MOD    = 'CEM';        % modulation matrix: 'CEM' (reference point, exercise 2)
                              %                    'OEM' (orthogonal, Khansari 2012)
OPC_MOD       = struct('metodo', METODO_MOD, 'peso_pot', 2);

%% 2) DEMONSTRATIONS -------------------------------------------------------
[Data, Data_sh, att_demo, x0_demo] = load_3D_demos(ds_opt_dir, DATASET, TRAYECTORIAS, SUBMUESTREO);
Xi = Data(1:3,:);  Xi_dot = Data(4:6,:);
fprintf('Demonstrations: %d points from %d trajectories\n', size(Data,2), numel(TRAYECTORIAS));

%% 3) AUTONOMOUS DS x_dot = f(x) IN R3 (requirement 2.1) --------------------
%   LPV-DS:  f(x) = sum_k gamma_k(x) (A_k x + b_k)
%     gamma_k(x): posterior probability of Gaussian k (PC-GMM)
%     Constraints (P-QLF): A_k' P + P A_k < Q_k < 0,  b_k = -A_k x*
%   Linear:  f(x) = A (x - x*)
model = [];
if strcmp(DS_TIPO, 'lineal')
    model = crear_ds_lineal(att_demo);
    model.x0_all = x0_demo;
    model.origen = 'linear';
else
    if APRENDER_DS
        try
            opts = struct('gmm_type', 0, 'samplerIter', 40, 'constr_type', 2);
            model = learn_lpvds_3D(Data, Data_sh, att_demo, opts);
            model.x0_all = x0_demo;
            model.origen = 'learned (PC-GMM + P-QLF)';
        catch err
            warning('The DS could not be learned (%s).\nUsing the pre-learned model.', err.message);
            model = [];
        end
    end
    if isempty(model)
        S = load(fullfile(ds_opt_dir, 'models', '3D-Via-point', '3D-Via-point_pqlf_2.mat'));
        model = struct('ds_gmm', S.ds_gmm, 'A_k', S.A_k, 'b_k', S.b_k, 'P', S.P_est, ...
                       'att', S.att, 'constr_type', S.constr_type, 'x0_all', S.x0_all);
        model.f = @(x) lpv_ds(x, model.ds_gmm, model.A_k, model.b_k);
        model.origen = 'pre-learned (ds-opt/models, P-QLF)';
    end
end
att = model.att;
f   = model.f;
fprintf('DS %s with K = %d components\n', model.origen, numel(model.ds_gmm.Priors));

pred = f(Xi);
rmse = sqrt(mean(sum((pred - Xi_dot).^2, 1)));
cos_sim = mean(sum(pred.*Xi_dot,1) ./ max(sqrt(sum(pred.^2,1)).*sqrt(sum(Xi_dot.^2,1)), eps));
fprintf('Demonstrations: velocity RMSE = %.3f m/s, mean cosine similarity = %.2f\n', rmse, cos_sim);

% Nominal trajectory (DS without obstacles) from the first starting point
x0 = model.x0_all(:,1);
ds_nominal = @(x,t) ds_modulado(x, t, f, [], V_MAX);
[X_nom, t_nom] = integrar_ds(ds_nominal, x0, 0.005, 40, att, 0.005);
s_arc = [0 cumsum(sqrt(sum(diff(X_nom,1,2).^2,1)))];
s_arc = s_arc / s_arc(end);
punto  = @(frac) X_nom(:, find(s_arc >= frac, 1));     % point at frac % of the path
tiempo = @(frac) t_nom(find(s_arc >= frac, 1));

lims = [min(Xi,[],2) - 0.10, max(Xi,[],2) + 0.10];     % workspace box

%% 4) FIGURE 1: demonstrations, GMM and learned DS -------------------------
figure('Name', 'Learned DS', 'Color', 'w', 'Position', [60 60 1000 700]); hold on; grid on;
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

%% 5) FIGURE 2: LYAPUNOV STABILITY (requirement 2.1) ------------------------
%   Analytical: A_k'P + P A_k < 0 for all k  ->  V_dot < 0
%   Empirical : V(x(t)) and V_dot along trajectories + Monte Carlo
est = analizar_estabilidad(model, lims, V_MAX, 8);
guardar_figura(est.fig, fullfile(dir_res, 'fig2_lyapunov.png'));

%% 6) FIGURE 3: ONE ELLIPSOID AND >= 5 TRAJECTORIES (requirements 2.2-2.4) --
%   Ellipsoid (Gamma = sum (xt_i/a_i)^2) on the nominal trajectory and 8
%   starting points ABOVE, BELOW and at the SIDES, behind the obstacle.
c_el = punto(0.50);
obs_elipsoide = crear_obstaculo(c_el, [0.09; 0.06; 0.05], 'R', rotz(pi/6), ...
    'margen', 0.02, 'nombre', 'ellipsoid', 'color', [0.85 0.33 0.10]);
[x0_al, etq_al] = puntos_alrededor(c_el, att, 0.22, 0.12);
figura_trayectorias(f, att, obs_elipsoide, x0_al, etq_al, V_MAX, ...
    sprintf('Ellipsoid - DS %s', model.origen), OPC_MOD);
guardar_figura(gcf, fullfile(dir_res, 'fig3a_elipsoide_ds.png'));
% Same case with a linear DS (straight flow: the effect of M(x) is clearer)
model_lin = crear_ds_lineal(att);
figura_trayectorias(model_lin.f, att, obs_elipsoide, x0_al, etq_al, V_MAX, ...
    'Ellipsoid - linear DS', OPC_MOD);
guardar_figura(gcf, fullfile(dir_res, 'fig3b_elipsoide_ds_lineal.png'));

%% 7) FIGURE 4: MULTIPLE OBSTACLES AND NON-SPHERICAL SHAPES (extras L1, L2)
%   - capsule (segment + radius)
%   - CONCAVE L-shaped obstacle built from two superellipsoids, with the
%     reference point in the region shared by both parts (the L is
%     star-shaped with respect to it, as the CEM requires)
%   The two obstacles are combined with the weighted interpolation.
c_cap = punto(0.30);
obs_capsula = crear_obstaculo(c_cap, [], 'tipo', 'capsula', ...
    'extremos', [-0.10 0.10; -0.03 0.03; 0 0], 'radio', 0.045, ...
    'margen', 0.02, 'nombre', 'capsule', 'color', [0.20 0.60 0.40]);
c_L = punto(0.72);
partes_L(1) = crear_obstaculo([0; 0; 0],        [0.10; 0.035; 0.05], 'potencia', 2);
partes_L(2) = crear_obstaculo([0.065; 0.08; 0], [0.035; 0.08; 0.05], 'potencia', 2);
obs_L = crear_obstaculo(c_L, [], 'tipo', 'compuesto', 'partes', partes_L, ...
    'referencia', [0.065; 0.017; 0], ...
    'margen', 0.02, 'nombre', 'concave L', 'color', [0.30 0.45 0.80]);
[x0_c, etq_c] = puntos_alrededor(c_cap, att, 0.15, 0.10);
figura_trayectorias(f, att, [obs_capsula, obs_L], x0_c, etq_c, V_MAX, ...
    'Capsule + concave obstacle (composition of ellipsoids)', OPC_MOD);
guardar_figura(gcf, fullfile(dir_res, 'fig4_formas_complejas.png'));

%% 7b) FIGURE 5: OEM vs CEM (session "Obstacle Avoidance applied to DS") -----
%   Thin ellipsoid perpendicular to the flow, linear DS f = -(x - x*) as
%   in exercise 2, and 25 starting points behind the obstacle.
%   OEM (E = [n e1 e2]) creates local minima on the flat face; CEM
%   (E = [r e1 e2]) converges in every case.
u_ = (x0 - att) / norm(x0 - att);
v_ = cross(u_, [0;0;1]);  v_ = v_ / norm(v_);  w_ = cross(u_, v_);
obs_fino = crear_obstaculo(att + 0.30*u_, [0.03; 0.14; 0.10], 'R', [u_ v_ w_], ...
    'margen', 0.02, 'nombre', 'thin ellipsoid', 'color', [0.62 0.36 0.36]);
[a_, b_] = meshgrid(linspace(-0.12, 0.12, 5), linspace(-0.09, 0.09, 5));
X0_oc = repmat(att + 0.55*u_, 1, 25) + v_*a_(:)' + w_*b_(:)';
f_radial = @(x) -(x - repmat(att, 1, size(x,2)));
fprintf('OEM vs CEM (linear DS, thin ellipsoid):\n');
figura_oem_cem(f_radial, att, obs_fino, X0_oc, V_MAX, 30);
guardar_figura(gcf, fullfile(dir_res, 'fig5_oem_vs_cem.png'));

%% 8) ROBOT SCENE: objects on the table --------------------------------------
%   All robot obstacles rest on the table (z = Z_MESA) and stick out 3 cm
%   above the nominal trajectory: the gripper can only pass over them or
%   at the sides (never underneath, which would drive the vertical tool
%   shaft through the object).
MARGEN    = 0.06;   % gripper safety margin [m] (~ flange radius)
Z_MESA    = 0.15;   % [m]
SOBRESALE = 0.03;   % [m]
en_mesa_c = @(pt) [pt(1); pt(2); (pt(3) + SOBRESALE + Z_MESA)/2];   % centre
en_mesa_h = @(pt) (pt(3) + SOBRESALE - Z_MESA)/2;                    % half-height

% E0, E1, E4: cylinder + box (multiple obstacles)
p1 = punto(0.28);
obs_cilindro = crear_obstaculo(en_mesa_c(p1), [0.05; 0.05; en_mesa_h(p1)], ...
    'potencia', [1; 1; 4], 'margen', MARGEN, 'nombre', 'cylinder', 'color', [0.85 0.33 0.10]);
p2 = punto(0.70);
obs_caja = crear_obstaculo(en_mesa_c(p2), [0.06; 0.06; en_mesa_h(p2)], ...
    'potencia', [2; 2; 4], 'margen', MARGEN, 'nombre', 'box', 'color', [0.30 0.45 0.80]);
obs_estaticos = [obs_cilindro, obs_caja];

% E2: box moving back and forth on the table (continuous x_obs(t)) while
% rotating about its vertical axis; it crosses the path just when the
% gripper would pass (like the obstacles with xd and w in exercise 2)
p3 = punto(0.50);
obs_movil = crear_obstaculo(en_mesa_c(p3), [0.05; 0.05; en_mesa_h(p3)], 'potencia', [2; 2; 4], ...
    'margen', MARGEN, 'mov', @(t) mov_oscilante(t, en_mesa_c(p3), [0.12; 0; 0], 5, tiempo(0.50)), ...
    'w', [0; 0; 0.6], 'nombre', 'moving box', 'color', [0.60 0.20 0.60]);

% E3: tilted capsule (resting on the table) + concave L-shaped wall
p4 = punto(0.30);
obs_cap_mesa = crear_obstaculo([p4(1:2); Z_MESA], [], 'tipo', 'capsula', ...
    'extremos', [-0.08 0.02; 0 0; 0 p4(3) + SOBRESALE - Z_MESA - 0.045], 'radio', 0.045, ...
    'margen', MARGEN, 'nombre', 'capsule', 'color', [0.20 0.60 0.40]);
p5 = punto(0.70);
hL = en_mesa_h(p5);
partes_Lm(1) = crear_obstaculo([0; 0; 0],        [0.08; 0.03; hL], 'potencia', [2; 2; 4]);
partes_Lm(2) = crear_obstaculo([0.05; 0.07; 0],  [0.03; 0.07; hL], 'potencia', [2; 2; 4]);
obs_L_mesa = crear_obstaculo(en_mesa_c(p5), [], 'tipo', 'compuesto', 'partes', partes_Lm, ...
    'referencia', [0.05; 0.015; 0], ...
    'margen', MARGEN, 'nombre', 'L-shaped wall', 'color', [0.30 0.45 0.80]);

%% 9) ROBOT AND CONTROLLERS ---------------------------------------------------
[robot, lim] = crear_robot_lwr(0.5);   % 7-DOF LWR, 0.5 kg / 10 cm gripper

p = struct();
p.T_max  = 25;          % [s]
p.tol    = 0.005;       % arrival at the attractor [m]
p.tol_ori = 0.02;       % arrival at the target orientation [rad]
p.att    = att;
p.P_lyap = model.P;     % to log V(x) = (x-x*)'P(x-x*)
% Orientation: the gripper starts pointing down and the orientation DS
% rotates it 90 degrees about its axis during the motion
R_ini   = [1 0 0; 0 -1 0; 0 0 -1];
p.R_d   = R_ini * rotz(pi/2);
p.k_w   = 1.5;          % orientation DS gain [1/s]
p.w_max = 1.0;          % angular velocity saturation [rad/s]
% Real limits of the LWR 4+
p.qd_max  = lim.qd_max;
p.tau_max = lim.tau_max;
% Null space: elbow posture + repulsion of the arm body
p.q_rest = [0 -30 0 90 0 -60 0] * pi/180;
p.evitar_brazo  = true;
p.d0            = 0.10; % influence distance [m]
p.radio_eslabon = 0.06; % [m]
% --- KINEMATIC control (requirement 2.4): q_dot = J^# [x_dot_mod; w] + N q_dot_0
p.dt_cin     = 0.01;    % [s]
p.lambda_dls = 0.02;    % damping of the pseudo-inverse
p.Kn_cin     = 0.5;     % preferred posture [1/s]
p.k_rep_cin  = 10;      % arm repulsion (velocity)
p.a_max      = 1.5;     % max Cartesian acceleration [m/s^2] (smooths velocity changes)
p.alfa_max   = 3.0;     % max angular acceleration [rad/s^2]
% --- PASSIVE control with dynamics (extra, E4)
p.dt      = 0.003;      % [s]
p.lambda1 = 100;        % damping along the flow [N s/m]
p.lambda2 = 150;        % damping perpendicular to it [N s/m]
p.Do      = 10;         % orientation damping [N m s/rad]
p.Kn      = 5;          % posture (null space) [N m/rad]
p.Dn      = 1;          % [N m s/rad]
p.k_rep   = 300;        % arm repulsion [N/m]
p.F_ext   = @(t) zeros(3,1);

% Initial configuration by inverse kinematics (gripper pointing down)
[q0, ok] = ik_dls(robot, x0, R_ini, p.q_rest, p.q_rest);
if ~ok, warning('The inverse kinematics of the starting point did not fully converge.'); end

%% 10) ARM SCENARIOS -----------------------------------------------------------
sin_F = @(t) zeros(3,1);
F_push = [0; 0; -25];                     % 25 N downward push, 0.3 s
esc = struct('id', {}, 'nombre', {}, 'obs', {}, 'modular', {}, 'control', {}, 'F_ext', {});
esc(end+1) = struct('id', 0, 'nombre', 'E0 - DS without modulation', ...
    'obs', obs_estaticos, 'modular', false, 'control', 'cinematico', 'F_ext', sin_F);
esc(end+1) = struct('id', 1, 'nombre', 'E1 - Multiple static obstacles', ...
    'obs', obs_estaticos, 'modular', true, 'control', 'cinematico', 'F_ext', sin_F);
esc(end+1) = struct('id', 2, 'nombre', 'E2 - Dynamic obstacle', ...
    'obs', obs_movil, 'modular', true, 'control', 'cinematico', 'F_ext', sin_F);
esc(end+1) = struct('id', 3, 'nombre', 'E3 - Capsule and concave wall', ...
    'obs', [obs_cap_mesa, obs_L_mesa], 'modular', true, 'control', 'cinematico', 'F_ext', sin_F);
esc(end+1) = struct('id', 4, 'nombre', 'E4 - Passive control + disturbance', ...
    'obs', obs_estaticos, 'modular', true, 'control', 'pasivo', ...
    'F_ext', @(t) F_push * (t >= 0.8 && t < 1.1));

resultados = {};
for e = esc(ismember([esc.id], ESCENARIOS))
    etiq_control = struct('cinematico', 'kinematic', 'pasivo', 'passive');   % display label
    fprintf('\n=== %s (%s control) ===\n', e.nombre, etiq_control.(e.control));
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
    fprintf('  t = %.2f s simulated in %.1f s of computation | converged: %d\n', ...
        res.t(end), res.tiempo_calculo, res.convergido);
    fprintf('  min clearance gripper: %s cm | arm: %s cm\n', ...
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

%% 10b) INTERACTIVE E2: move the obstacle with the arrow keys ------------------
%   Same controller as E2 (modulated DS + q_dot = J^# x_dot_mod), but the
%   obstacle velocity is chosen by the user in real time.
%   Arrows: move | A/D, W/S: camera | Space: pause | R: reset | Q: quit
if E2_TECLADO
    fprintf('\n=== Interactive E2: click on the figure and use the arrow keys (Q to quit) ===\n');
    pe = p;  pe.dt = p.dt_cin;
    ri = simulacion_interactiva(robot, f, q0, obs_movil, pe, V_MAX, OPC_MOD, Z_MESA);
    if numel(ri.t) > 1
        figure('Name', 'Interactive E2', 'Color', 'w', 'Position', [100 100 900 500]);
        subplot(2,1,1); plot(ri.t, 100*ri.dist_ee, 'b-', ri.t, 100*ri.dist_arm, 'r-', 'LineWidth', 1.5);
        hold on; plot(ri.t([1 end]), [0 0], 'k--'); grid on;
        ylabel('clearance [cm]'); legend('gripper', 'arm', 'Location', 'best');
        title('Interactive E2: clearance with the obstacle moved by hand');
        subplot(2,1,2); plot(ri.t, sqrt(sum(ri.xd.^2,1)), 'b-', 'LineWidth', 1.5); grid on;
        xlabel('t [s]'); ylabel('|x_{dot}| [m/s]');
        guardar_figura(gcf, fullfile(dir_res, 'fig_E2_interactivo.png'));
        fprintf('  min clearance: gripper %.1f cm | arm %.1f cm\n', ...
            100*min(ri.dist_ee(:)), 100*min(ri.dist_arm(:)));
    end
end

%% 11) SUMMARY TABLE -----------------------------------------------------------
fprintf('\n%-36s %5s %6s %10s %10s %9s %8s\n', 'Scenario', 'conv', 't [s]', ...
    'grip[cm]', 'arm[cm]', 'ori[deg]', 'sat[%]');
for i = 1:numel(resultados)
    r = resultados{i};
    fprintf('%-36s %5d %6.2f %10.1f %10.1f %9.2f %8.1f\n', r.nombre, r.convergido, r.t(end), ...
        100*min(r.dist_ee(:)), 100*min(r.dist_arm(:)), ...
        norm(r.e_o(:,end))*180/pi, 100*mean(r.sat));
end
p_guardado = rmfield(p, 'F_ext');                 % without function handles
modelo_guardado = rmfield(model, 'f');
if ~isempty(resultados)
    estabilidad = rmfield(est, 'fig');
    save(fullfile(dir_res, 'resultados.mat'), 'resultados', 'modelo_guardado', 'p_guardado', 'X_nom', 'estabilidad', '-v7');
end
fprintf('\nFigures and data saved in %s\n', dir_res);
