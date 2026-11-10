function animar_simulacion(robot, res, att, titulo, fichero_video, estilo, z_mesa, interactivo)
%ANIMAR_SIMULACION Visor 3D interactivo de una simulacion (brazo, obstaculos, estela).
%
%   animar_simulacion(robot, res, att, titulo, fichero_video, estilo, z_mesa, interactivo)
%
%   1) Reproduce la simulacion una vez (y la graba si se da fichero_video).
%   2) Si interactivo = true, queda abierto un VISOR con controles:
%        - Arrastrar con el raton : girar la camara (rotate3d activado)
%        - Rueda del raton        : zoom
%        - [Pausa/Reproducir]     : la animacion se repite en bucle
%        - Barra de tiempo        : ir a cualquier instante (pausa automatica)
%        - Menu "Vista"           : isometrica, desde el robot, lateral, superior...
%        - [Orbitar]              : la camara gira sola alrededor de la escena
%        - Velocidad              : x0.25 ... x2
%        - [Continuar]            : cierra el visor y sigue con el script
%      Se puede girar la camara mientras la animacion se reproduce.
%
%   estilo : 'toolbox' (robot.plot/animate) o 'solido' (dibujar_brazo_solido).
%            Si 'toolbox' falla, se usa 'solido'.
%   z_mesa : altura de la mesa (se dibuja si se da)
%
%   NOTA (Robotics Toolbox 9.10): robot.plot con 'workspace' y sin suelo
%   ('notiles') deja opt.floorlevel vacio y falla al dibujar la base
%   ("Unable to perform assignment... 1-by-1 ... 0-by-0"). Se evita
%   pasando 'floorlevel' explicitamente.

if nargin < 5, fichero_video = ''; end
if nargin < 6 || isempty(estilo), estilo = 'toolbox'; end
if nargin < 7, z_mesa = []; end
if nargin < 8, interactivo = true; end

obs = res.obstaculos;
N = numel(res.t);
paso = max(1, round(0.03 / mean(diff(res.t))));     % ~33 fotogramas/s

fig = figure('Name', ['Animacion: ' titulo], 'Color', 'w', 'Position', [80 60 1100 800]);
ax = axes('Parent', fig, 'Position', [0.06 0.16 0.9 0.78]);
hold(ax, 'on'); grid(ax, 'on');

ws = [-0.9 0.3 -0.7 0.7 0 1.2];
if ~isempty(z_mesa)      % mesa
    patch([-0.85 -0.25 -0.25 -0.85], [-0.6 -0.6 0.6 0.6], z_mesa*[1 1 1 1], ...
          [0.85 0.8 0.7], 'FaceAlpha', 0.5, 'EdgeColor', [0.5 0.45 0.4], 'Parent', ax);
end
hobs = cell(1, numel(obs));
for k = 1:numel(obs)
    hobs{k} = dibujar_obstaculo(obs(k), res.t(1), 0.8, true);
end
plot3(ax, att(1), att(2), att(3), 'kp', 'MarkerSize', 16, 'MarkerFaceColor', 'y');
estela = plot3(ax, res.x(1,1), res.x(2,1), res.x(3,1), 'b-', 'LineWidth', 2);
axis(ax, 'equal'); axis(ax, ws); view(ax, -150, 25);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
ht = title(ax, titulo);

usar_toolbox = strcmp(estilo, 'toolbox');
if usar_toolbox
    try
        % robot.animate actualiza TODOS los graficos con el nombre del
        % robot: se borran los de animaciones anteriores
        delete(findobj('Tag', robot.name));
        robot.plot(res.q(:,1)', 'workspace', ws, 'floorlevel', ws(5), 'delay', 0);
    catch err
        warning('robot.plot no disponible (%s): se usa el brazo solido.', err.message);
        usar_toolbox = false;
    end
end
hb = [];
if ~usar_toolbox
    hb = dibujar_brazo_solido(robot, res.q(:,1)');
end
camlight(ax, 'headlight'); lighting(ax, 'gouraud');
axis(ax, ws);

% Estado compartido con los callbacks
G = struct('robot', robot, 'res', res, 'obs', obs, 'titulo', titulo, ...
           'usar_toolbox', usar_toolbox, 'hb', hb, 'hobs', {hobs}, ...
           'estela', estela, 'ht', ht, 'ax', ax, 'slider', [], 'i', 1);
setappdata(fig, 'G', G);

%% 1) Primera reproduccion (y grabacion de video)
vw = [];
tam_video = [];                          % tamano fijo de los fotogramas del video
if ~isempty(fichero_video)
    try
        vw = VideoWriter(fichero_video, 'MPEG-4');
    catch
        vw = VideoWriter(fichero_video);
    end
    vw.FrameRate = round(1 / (paso * mean(diff(res.t))));
    open(vw);
end
rotate3d(fig, 'on');                     % se puede girar ya durante la reproduccion
for i = 1:paso:N
    if ~ishandle(fig), return; end
    dibujar_frame(fig, i);
    drawnow;
    if ~isempty(vw), tam_video = escribir_fotograma(vw, fig, tam_video); end
end
dibujar_frame(fig, N);
if ~isempty(vw), close(vw); end
if ~interactivo || ~ishandle(fig), return; end

%% 2) Visor interactivo
setappdata(fig, 'play', false);
setappdata(fig, 'orbita', false);
setappdata(fig, 'salir', false);
setappdata(fig, 'vel', 1);

uicontrol(fig, 'Style', 'pushbutton', 'String', 'Reproducir', 'Units', 'normalized', ...
    'Position', [0.02 0.03 0.09 0.05], 'Callback', @(s,e) cb_play(fig, s));
G = getappdata(fig, 'G');
G.slider = uicontrol(fig, 'Style', 'slider', 'Units', 'normalized', ...
    'Position', [0.12 0.035 0.36 0.04], 'Min', 1, 'Max', N, 'Value', N, ...
    'SliderStep', [1/max(N-1,1) 0.1], 'Callback', @(s,e) cb_slider(fig, s));
setappdata(fig, 'G', G);
uicontrol(fig, 'Style', 'text', 'String', 'Vista:', 'Units', 'normalized', ...
    'Position', [0.49 0.03 0.05 0.04], 'BackgroundColor', 'w');
uicontrol(fig, 'Style', 'popupmenu', 'Units', 'normalized', ...
    'String', {'isometrica', 'desde el robot (+x)', 'lateral (-y)', 'superior', 'desde el fondo (-x)'}, ...
    'Position', [0.54 0.03 0.14 0.05], 'Callback', @(s,e) cb_vista(fig, s));
uicontrol(fig, 'Style', 'togglebutton', 'String', 'Orbitar', 'Units', 'normalized', ...
    'Position', [0.69 0.03 0.07 0.05], 'Callback', @(s,e) setappdata(fig, 'orbita', get(s, 'Value') == 1));
uicontrol(fig, 'Style', 'popupmenu', 'Units', 'normalized', ...
    'String', {'x0.25', 'x0.5', 'x1', 'x2'}, 'Value', 3, ...
    'Position', [0.77 0.03 0.07 0.05], 'Callback', @(s,e) cb_vel(fig, s));
uicontrol(fig, 'Style', 'pushbutton', 'String', 'Continuar >>', 'Units', 'normalized', ...
    'Position', [0.86 0.03 0.12 0.05], 'Callback', @(s,e) setappdata(fig, 'salir', true));
uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'BackgroundColor', 'w', ...
    'Position', [0.02 0.085 0.96 0.03], 'HorizontalAlignment', 'left', ...
    'String', 'Arrastra con el raton para girar la camara | rueda: zoom | la barra mueve el tiempo | "Continuar" pasa al siguiente escenario');

i = N;
while ishandle(fig) && ~getappdata(fig, 'salir')
    if getappdata(fig, 'play')
        G = getappdata(fig, 'G');
        i = G.i + max(1, round(paso * getappdata(fig, 'vel')));
        if i > N, i = 1; end                         % bucle
        dibujar_frame(fig, i);
    end
    if getappdata(fig, 'orbita')
        camorbit(ax, 0.6, 0, 'data', [0 0 1]);
    end
    drawnow;
    pause(0.03);
end
if ishandle(fig), close(fig); end
end

%% ---------------------------------------------------------------------------
function dibujar_frame(fig, i)
G = getappdata(fig, 'G');
q = G.res.q(:,i)';
if G.usar_toolbox
    G.robot.animate(q);
else
    G.hb = dibujar_brazo_solido(G.robot, q, G.hb);
end
for k = 1:numel(G.obs)
    if ~isempty(G.obs(k).mov) || any(G.obs(k).vel ~= 0) || any(G.obs(k).w ~= 0)
        delete(G.hobs{k});
        G.hobs{k} = dibujar_obstaculo(G.obs(k), G.res.t(i), 0.8, true);
    end
end
set(G.estela, 'XData', G.res.x(1,1:i), 'YData', G.res.x(2,1:i), 'ZData', G.res.x(3,1:i));
set(G.ht, 'String', sprintf('%s   t = %.2f s', G.titulo, G.res.t(i)));
if ~isempty(G.slider) && ishandle(G.slider), set(G.slider, 'Value', i); end
G.i = i;
setappdata(fig, 'G', G);
end

function cb_play(fig, boton)
play = ~getappdata(fig, 'play');
setappdata(fig, 'play', play);
if play, set(boton, 'String', 'Pausa'); else, set(boton, 'String', 'Reproducir'); end
end

function cb_slider(fig, s)
setappdata(fig, 'play', false);
b = findobj(fig, 'Style', 'pushbutton', 'String', 'Pausa');
if ~isempty(b), set(b, 'String', 'Reproducir'); end
dibujar_frame(fig, max(1, round(get(s, 'Value'))));
end

function cb_vista(fig, s)
G = getappdata(fig, 'G');
vistas = [-150 25; 90 15; 0 5; 0 90; -90 15];  % [azimut elevacion]
v = vistas(get(s, 'Value'), :);
view(G.ax, v(1), v(2));
end

function cb_vel(fig, s)
v = [0.25 0.5 1 2];
setappdata(fig, 'vel', v(get(s, 'Value')));
end

function tam = escribir_fotograma(vw, fig, tam)
% getframe puede devolver fotogramas de tamano ligeramente distinto (escala
% de Windows, ventana redimensionada) y VideoWriter exige que todos midan
% lo mismo: se fija el tamano del primero (par, como pide H.264) y los
% demas se recortan o se rellenan de blanco hasta ese tamano.
im = getframe(fig);
im = im.cdata;
if isempty(tam)
    tam = 2 * floor([size(im,1) size(im,2)] / 2);
end
out = 255 * ones(tam(1), tam(2), 3, 'uint8');
h = min(tam(1), size(im,1));  w = min(tam(2), size(im,2));
out(1:h, 1:w, :) = im(1:h, 1:w, :);
writeVideo(vw, out);
end
