function res = simulacion_interactiva(robot, f, q0, obstaculos, p, v_max, opc_mod, z_mesa, opciones)
%SIMULACION_INTERACTIVA Scenario E2 in real time: the moving obstacle is
%   driven with the keyboard ARROW KEYS while the arm avoids it.
%
%   res = simulacion_interactiva(robot, f, q0, obstaculos, p, v_max, opc_mod, z_mesa, opciones)
%
%   It is the same control loop as simular_robot_cinematico
%   (q_dot = J^# [x_dot_mod; w] + N q_dot_0, acceleration limit and joint
%   saturation), but the obstacle does not follow a preset trajectory: its
%   velocity is chosen by the user at every instant. The modulation
%   receives that velocity (c_dot) just as in E2, so the arm reacts to an
%   obstacle that approaches or moves away.
%
%   KEYS (with the figure window active)
%     Arrows       move the obstacle on the table (relative to the camera:
%                  "up" = away from the camera)
%     A / D        rotate the camera left / right
%     W / S        raise / lower the camera
%     Space / P    pause
%     R            reset the arm to the initial posture
%     Q / Esc      quit (returns the log in res)
%   In MATLAB R2019a+ the camera can also be rotated by dragging with the
%   mouse and zoomed with the wheel.
%
%   obstaculos : array; the controlled one is opciones.indice (default: the
%                first with a 'mov' trajectory or a velocity, otherwise 1)
%   opciones   : .v_obs   obstacle speed while an arrow is held [m/s] (0.15)
%                .tau_obs time constant of the obstacle start/stop [s] (0.25)
%                .T_max   maximum duration [s] (inf)
%                .titulo  figure title
%                .limites [xmin xmax ymin ymax] of the table for the obstacle
%                .guion   @(t) -> [right; forward] in {-1,0,1}, or [] to use
%                         the keys (tests and recordings without a keyboard)
%                .capturas folder: saves a PNG every 'cada' frames
%                .cada    (3)
%
%   res: t, x, xd, v_cmd, c_obs, dist_ee, dist_arm (session log)

if nargin < 8, z_mesa = []; end
if nargin < 9, opciones = struct(); end
v_obs   = opcion(opciones, 'v_obs', 0.15);
tau_obs = opcion(opciones, 'tau_obs', 0.25);
T_max   = opcion(opciones, 'T_max', inf);
titulo  = opcion(opciones, 'titulo', 'Interactive E2: move the obstacle with the arrow keys');
lim_xy  = opcion(opciones, 'limites', [-0.85 -0.25 -0.60 0.60]);
guion   = opcion(opciones, 'guion', []);
capt    = opcion(opciones, 'capturas', '');
cada    = opcion(opciones, 'cada', 3);
ind = opcion(opciones, 'indice', []);
if isempty(ind)
    ind = find(arrayfun(@(o) ~isempty(o.mov) || any(o.vel ~= 0), obstaculos), 1);
    if isempty(ind), ind = 1; end
end

% The controlled obstacle gets a "free" position/velocity: they are stored
% in c0 and vel so that estado_obstaculo(obs, t) returns c(t) = c and
% c_dot = vel at the current instant (c0 = c - vel t).
c_ini = estado_obstaculo(obstaculos(ind), 0);
obstaculos(ind).mov = [];
c = c_ini;  vel = zeros(3,1);
obstaculos(ind).c0 = c;  obstaculos(ind).vel = vel;

dt = p.dt_cin;  dt_frame = 0.04;  n_sub = max(1, round(dt_frame / dt));
a_max = inf;     if isfield(p, 'a_max'),    a_max = p.a_max;    end
alfa_max = inf;  if isfield(p, 'alfa_max'), alfa_max = p.alfa_max; end
p_rep = p;  p_rep.k_rep = p.k_rep_cin;
n = robot.n;  ql = robot.qlim;  K = numel(obstaculos);

%% Figure
fig = figure('Name', titulo, 'Color', 'w', 'Position', [80 60 1100 800], ...
             'NumberTitle', 'off', 'KeyPressFcn', @tecla_pulsada, 'KeyReleaseFcn', @tecla_soltada);
ax = axes('Parent', fig, 'Position', [0.05 0.08 0.9 0.84]);
hold(ax, 'on'); grid(ax, 'on');
ws = [-0.9 0.3 -0.7 0.7 0 1.2];
if ~isempty(z_mesa)
    patch([-0.85 -0.25 -0.25 -0.85], [-0.6 -0.6 0.6 0.6], z_mesa*[1 1 1 1], ...
          [0.85 0.8 0.7], 'FaceAlpha', 0.5, 'EdgeColor', [0.5 0.45 0.4], 'Parent', ax);
end
hobs = cell(1, K);
for k = 1:K, hobs{k} = dibujar_obstaculo(obstaculos(k), 0, 0.8, true); end
plot3(ax, p.att(1), p.att(2), p.att(3), 'kp', 'MarkerSize', 16, 'MarkerFaceColor', 'y');
estela = plot3(ax, nan, nan, nan, 'b-', 'LineWidth', 2);
hb = dibujar_brazo_solido(robot, q0(:)');
axis(ax, 'equal'); axis(ax, ws); view(ax, -150, 25);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
camlight(ax, 'headlight'); lighting(ax, 'gouraud');
ht = title(ax, titulo);
annotation(fig, 'textbox', [0.02 0.005 0.96 0.05], 'EdgeColor', 'none', ...
    'String', 'Arrows: move obstacle | A/D, W/S: camera | Space: pause | R: reset arm | Q/Esc: quit', ...
    'HorizontalAlignment', 'center', 'FontSize', 10);
try                                   % MATLAB R2019a+: rotate/zoom with the mouse without a mode
    ax.Interactions = [rotateInteraction zoomInteraction];
    enableDefaultInteractivity(ax);
catch
end

estado = struct('teclas', [0 0 0 0], 'pausa', false, 'salir', false, 'reiniciar', false);
setappdata(fig, 'estado', estado);
setappdata(fig, 'ax', ax);

%% Log
Nb = 4000;  N = 0;
res.t = zeros(1,Nb);  res.x = zeros(3,Nb);  res.xd = zeros(3,Nb);
res.v_cmd = zeros(3,Nb);  res.c_obs = zeros(3,Nb);
res.dist_ee = zeros(K,Nb);  res.dist_arm = zeros(K,Nb);

%% Real-time loop
d_ee = inf(K,1);  d_arm = inf(K,1);
q = q0(:)';  t = 0;  v_cmd = zeros(3,1);  w_cmd = zeros(3,1);  i_frame = 0;
x_traza = zeros(3,0);
reloj = tic;  t_reloj0 = 0;
while ishandle(fig) && t < T_max
    d_guion = [];
    if ~isempty(guion), d_guion = guion(t); end   % may simulate key presses and return []
    est = getappdata(fig, 'estado');
    if est.salir, break; end
    if est.reiniciar
        q = q0(:)';  v_cmd(:) = 0;  w_cmd(:) = 0;  x_traza = zeros(3,0);
        est.reiniciar = false;  setappdata(fig, 'estado', est);
    end
    if est.pausa
        set(ht, 'String', sprintf('%s   [PAUSED]', titulo));
        drawnow;  pause(0.05);
        t_reloj0 = toc(reloj) - t;            % do not catch up the paused time
        continue
    end

    % Requested direction (keys or script) in camera axes -> world
    if isempty(d_guion)
        tk = est.teclas;                      % [left right up down]
        d_cam = [tk(2) - tk(1); tk(3) - tk(4)];
    else
        d_cam = d_guion;
    end
    [adelante, derecha] = ejes_camara(ax);
    d = derecha * d_cam(1) + adelante * d_cam(2);
    if norm(d) > 0, d = d / norm(d); end
    v_obj = v_obs * d;

    for s = 1:n_sub
        % Obstacle: first-order response towards the requested velocity (no jumps)
        vel = vel + (dt / tau_obs) * (v_obj - vel);
        c_nuevo = c + dt * vel;
        if c_nuevo(1) < lim_xy(1) || c_nuevo(1) > lim_xy(2), vel(1) = 0; c_nuevo(1) = c(1); end
        if c_nuevo(2) < lim_xy(3) || c_nuevo(2) > lim_xy(4), vel(2) = 0; c_nuevo(2) = c(2); end
        c = c_nuevo;
        obstaculos(ind).c0 = c - vel * t;
        obstaculos(ind).vel = vel;

        % Kinematic control (same as simular_robot_cinematico)
        T = robot.fkine(q);   if isobject(T), T = T.T; end
        x = T(1:3,4);  R = T(1:3,1:3);
        J = robot.jacob0(q);
        v_des = ds_modulado(x, t, f, obstaculos, v_max, opc_mod);
        w_des = ds_orientacion(R, p.R_d, p.k_w, p.w_max);
        v_cmd = limitar_cambio(v_cmd, v_des, a_max * dt);
        w_cmd = limitar_cambio(w_cmd, w_des, alfa_max * dt);
        Jdls = J' / (J*J' + p.lambda_dls^2 * eye(6));
        Nnull = eye(n) - pinv(J) * J;
        qd0 = -p.Kn_cin * (q(:) - p.q_rest(:));
        if p.evitar_brazo
            qd0 = qd0 + repulsion_brazo(robot, q, obstaculos, t, p_rep);
        end
        qd = Jdls * [v_cmd; w_cmd] + Nnull * qd0;
        sat = max(abs(qd) ./ p.qd_max(:));
        if sat > 1, qd = qd / sat; end

        % Log
        N = N + 1;
        if N > size(res.t, 2)                 % grow the log
            campos = fieldnames(res);
            for j = 1:numel(campos)
                res.(campos{j}) = [res.(campos{j}), zeros(size(res.(campos{j}),1), Nb)];
            end
        end
        res.t(N) = t;  res.x(:,N) = x;  res.xd(:,N) = J(1:3,:) * qd;
        res.v_cmd(:,N) = v_cmd;  res.c_obs(:,N) = c;
        if s == 1                              % distances: once per frame (cost)
            Pa = puntos_brazo(robot, q, 4);
            for k = 1:K
                [~, ~, dee] = gamma_obstaculo(x, obstaculos(k), t, false);
                [~, ~, dar] = gamma_obstaculo(Pa, obstaculos(k), t, false);
                d_ee(k) = dee;
                d_arm(k) = min(dar) - p.radio_eslabon;
            end
        end
        res.dist_ee(:,N) = d_ee;  res.dist_arm(:,N) = d_arm;

        q = q + dt * qd';
        q = min(max(q, ql(:,1)'), ql(:,2)');
        t = t + dt;
    end
    x_traza = [x_traza, x]; %#ok<AGROW>
    if size(x_traza, 2) > 400, x_traza = x_traza(:, end-399:end); end

    % Drawing
    if ~ishandle(fig), break; end
    hb = dibujar_brazo_solido(robot, q, hb);
    for k = 1:K
        delete(hobs{k});
        hobs{k} = dibujar_obstaculo(obstaculos(k), t, 0.8, true);
    end
    set(estela, 'XData', x_traza(1,:), 'YData', x_traza(2,:), 'ZData', x_traza(3,:));
    set(ht, 'String', sprintf(['%s\nt = %.1f s   |v| = %.2f m/s   gripper clearance = %.1f cm   ' ...
        'arm = %.1f cm   distance to target = %.1f cm'], titulo, t, norm(res.xd(:,N)), ...
        100*min(res.dist_ee(:,N)), 100*min(res.dist_arm(:,N)), 100*norm(x - p.att)));
    drawnow;
    i_frame = i_frame + 1;
    if ~isempty(capt) && mod(i_frame, cada) == 0
        print(fig, fullfile(capt, sprintf('f%04d.png', i_frame/cada)), '-dpng', '-r60');
    end
    if isempty(guion)                         % keep pace with the wall clock
        espera = (t - t_reloj0) - toc(reloj);
        if espera > 0, pause(espera); end
    end
end

campos = fieldnames(res);
for j = 1:numel(campos), res.(campos{j}) = res.(campos{j})(:, 1:N); end
res.obstaculos = obstaculos;
if ishandle(fig), close(fig); end

end

%% ===========================================================================
function tecla_pulsada(fig, evt)
e = getappdata(fig, 'estado');
ax = getappdata(fig, 'ax');
switch normalizar(evt.Key)
    case 'left',  e.teclas(1) = 1;
    case 'right', e.teclas(2) = 1;
    case 'up',    e.teclas(3) = 1;
    case 'down',  e.teclas(4) = 1;
    case 'a', camorbit(ax, -5, 0, 'data', [0 0 1]);
    case 'd', camorbit(ax,  5, 0, 'data', [0 0 1]);
    case 'w', [az, el] = view(ax); view(ax, az, min(el + 5, 89));
    case 's', [az, el] = view(ax); view(ax, az, max(el - 5, -10));
    case {'space', 'p'}, e.pausa = ~e.pausa;
    case 'r', e.reiniciar = true;
    case {'q', 'escape'}, e.salir = true;
end
setappdata(fig, 'estado', e);
end

function tecla_soltada(fig, evt)
e = getappdata(fig, 'estado');
switch normalizar(evt.Key)
    case 'left',  e.teclas(1) = 0;
    case 'right', e.teclas(2) = 0;
    case 'up',    e.teclas(3) = 0;
    case 'down',  e.teclas(4) = 0;
end
setappdata(fig, 'estado', e);
end

%% ===========================================================================
function k = normalizar(k)
% MATLAB: 'uparrow', 'leftarrow'...  Octave: 'up', 'left'...
k = lower(strrep(k, 'arrow', ''));
end

function [adelante, derecha] = ejes_camara(ax)
% Horizontal directions "into the screen" and "to the right"
try
    d = camtarget(ax) - campos(ax);
    d = d(:);
catch
    [az, el] = view(ax);
    d = -[sind(az)*cosd(el); -cosd(az)*cosd(el); sind(el)];
end
adelante = [d(1); d(2); 0];
if norm(adelante) < 1e-9, adelante = [1; 0; 0]; end   % top view
adelante = adelante / norm(adelante);
derecha = cross(adelante, [0; 0; 1]);
end

function v = limitar_cambio(v_ant, v_obj, dv_max)
dv = v_obj - v_ant;
nd = norm(dv);
if nd > dv_max, dv = dv * (dv_max / nd); end
v = v_ant + dv;
end

function val = opcion(s, campo, defecto)
if isfield(s, campo) && ~isempty(s.(campo)), val = s.(campo); else, val = defecto; end
end
