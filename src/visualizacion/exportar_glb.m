function exportar_glb(fichero, robot, res, att, z_mesa, X_ref, crear_html)
%EXPORTAR_GLB Exports a simulation as an ANIMATED 3D model (.glb, glTF 2.0).
%
%   exportar_glb(fichero, robot, res, att, z_mesa, X_ref, crear_html)
%
%   The .glb contains the whole scene and can be opened OUTSIDE MATLAB
%   (browser, Blender, glTF viewers...) with a freely rotating camera:
%     - LWR arm (pedestal, links, joints and gripper), ANIMATED
%     - obstacles (and their safety margin); moving ones are animated
%     - table, attractor, executed path (blue) and nominal path (grey)
%
%   If crear_html = true (default) an .html file is also generated with the
%   .glb embedded and the <model-viewer> viewer: double click -> it opens in
%   the browser with an orbit camera and a play/pause button.
%
%   Implementation: own binary glTF 2.0 writer (no toolboxes needed). The
%   links are rigid meshes whose nodes carry translation + rotation
%   (quaternion) animations sampled at 30 fps. The MATLAB frame (z up) is
%   converted to the glTF frame (y up) with a root node rotated -90 degrees
%   about x.

if nargin < 5, z_mesa = []; end
if nargin < 6, X_ref = []; end
if nargin < 7, crear_html = true; end

R_ESLABON = 0.06;  R_ARTIC = 0.065;  R_PINZA = 0.02;  R_PEDESTAL = 0.09;
naranja = [1 0.55 0.1 1];  gris = [0.75 0.75 0.75 1];  oscuro = [0.3 0.3 0.3 1];

%% Sampled instants (30 fps)
t = res.t;
nf = max(2, ceil((t(end) - t(1)) * 30) + 1);
idx = unique(round(linspace(1, numel(t), nf)));
tk = t(idx) - t(1);
K = numel(idx);

G = glb_nuevo();

%% Basic meshes
[cx, cy, cz] = cylinder(1, 24);
[sx, sy, sz] = sphere(16);
m_cil  = {};                          % unit cylinder (z axis, 0..1) with caps
m_cil{end+1} = {cx, cy, cz};
[tx, ty] = meshgrid(linspace(0, 2*pi, 25), [0 1]);
m_cil{end+1} = {cos(tx(1,:)).*[0;1], sin(tx(1,:)).*[0;1], zeros(2,25)};   % bottom cap
m_cil{end+1} = {cos(tx(1,:)).*[0;1], sin(tx(1,:)).*[0;1], ones(2,25)};    % top cap

%% Arm: segments and joints over time
O_k = zeros(3, robot.n + 2, K);
for k = 1:K
    [~, O_k(:,:,k)] = puntos_brazo(robot, res.q(:,idx(k))', 1);
end
n = robot.n;
segs = {};                                 % {i0, i1, radius, colour}
for j = 1:n
    if norm(O_k(:,j+1,1) - O_k(:,j,1)) > 1e-6
        segs(end+1,:) = {j, j+1, R_ESLABON, naranja}; %#ok<AGROW>
    end
end
segs(end+1,:) = {n+1, n+2, R_PINZA, oscuro};

hijos = {};
% pedestal (static)
pb = O_k(:,1,1);
[G, nd] = nodo_cilindro_estatico(G, m_cil, [pb(1:2); 0], pb, R_PEDESTAL, oscuro, 'pedestal');
hijos{end+1} = nd;
% animated links
for s = 1:size(segs,1)
    P0 = squeeze(O_k(:, segs{s,1}, :));
    P1 = squeeze(O_k(:, segs{s,2}, :));
    L  = norm(P1(:,1) - P0(:,1));
    mallas = escalar_mallas(m_cil, [segs{s,3} segs{s,3} L]);
    [G, mi] = glb_malla(G, mallas, segs{s,4}, sprintf('link_%d', s));
    Q = zeros(4, K);
    for k = 1:K
        Q(:,k) = quat_z_a(P1(:,k) - P0(:,k));
        if k > 1 && dot(Q(:,k), Q(:,k-1)) < 0, Q(:,k) = -Q(:,k); end   % continuity
    end
    [G, nd] = glb_nodo(G, mi, P0(:,1), Q(:,1), sprintf('link_%d', s));
    G = glb_animar(G, nd, tk, P0, Q);
    hijos{end+1} = nd; %#ok<AGROW>
end
% joints (animated spheres)
[G, mi_art] = glb_malla(G, {{R_ARTIC*sx, R_ARTIC*sy, R_ARTIC*sz}}, gris, 'joint');
for j = 2:n
    Pj = squeeze(O_k(:, j, :));
    [G, nd] = glb_nodo(G, mi_art, Pj(:,1), [], sprintf('joint_%d', j-1));
    G = glb_animar(G, nd, tk, Pj, []);
    hijos{end+1} = nd; %#ok<AGROW>
end

%% Obstacles
for o = 1:numel(res.obstaculos)
    ob = res.obstaculos(o);
    movil = ~isempty(ob.mov) || any(ob.vel ~= 0);
    gira  = any(ob.w ~= 0);
    C = zeros(3, K);  Qo = zeros(4, K);
    for k = 1:K
        [C(:,k), ~, Rk] = estado_obstaculo(ob, t(idx(k)));
        Qo(:,k) = rot2quat(Rk * ob.R');            % rotation with respect to the initial pose
        if k > 1 && dot(Qo(:,k), Qo(:,k-1)) < 0, Qo(:,k) = -Qo(:,k); end
    end
    capas = {0, 0.9; ob.margen, 0.15};
    for c = 1:2
        if c == 2 && ob.margen <= 0, continue; end
        [G, mi] = glb_malla(G, mallas_obstaculo(ob, capas{c,1}), [ob.color capas{c,2}], ...
                            sprintf('%s_%d', ob.nombre, c));
        [G, nd] = glb_nodo(G, mi, C(:,1), [], sprintf('%s_%d', ob.nombre, c));
        if gira
            G = glb_animar(G, nd, tk, C, Qo);
        elseif movil
            G = glb_animar(G, nd, tk, C, []);
        end
        hijos{end+1} = nd; %#ok<AGROW>
    end
end

%% Table, attractor and paths
if ~isempty(z_mesa)
    mesa = {{[-0.85 -0.25; -0.85 -0.25], [-0.6 -0.6; 0.6 0.6], z_mesa*ones(2)}};
    [G, mi] = glb_malla(G, mesa, [0.85 0.8 0.7 1], 'table');
    [G, nd] = glb_nodo(G, mi, [0;0;0], [], 'table');  hijos{end+1} = nd;
end
r_att = 0.02;
[G, mi] = glb_malla(G, {{r_att*sx, r_att*sy, r_att*sz}}, [1 0.9 0 1], 'attractor');
[G, nd] = glb_nodo(G, mi, att(:), [], 'attractor');  hijos{end+1} = nd;
[G, mi] = glb_linea(G, res.x, [0.1 0.3 1 1], 'path');
[G, nd] = glb_nodo(G, mi, [0;0;0], [], 'path');  hijos{end+1} = nd;
if ~isempty(X_ref)
    [G, mi] = glb_linea(G, X_ref, [0.4 0.4 0.4 1], 'nominal');
    [G, nd] = glb_nodo(G, mi, [0;0;0], [], 'nominal');  hijos{end+1} = nd;
end

%% Root node (z up -> y up) and writing
raiz = struct('name', 'escena', 'rotation', [-sqrt(0.5) 0 0 sqrt(0.5)], 'children', {hijos});
G.nodes{end+1} = raiz;
bytes = glb_escribir(G, numel(G.nodes) - 1, fichero);
fprintf('  Exported %s (%.0f kB, %d frames)\n', fichero, numel(bytes)/1024, K);

if crear_html
    titulo = '';
    if isfield(res, 'nombre'), titulo = res.nombre; end
    try
        escribir_html(fichero, bytes, titulo);
    catch err
        warning('The HTML viewer could not be created: %s', err.message);
    end
end
end

%% =========================================================================
%  Scene construction
%% =========================================================================
function m = escalar_mallas(mallas, s)
m = mallas;
for i = 1:numel(m)
    m{i} = {s(1)*m{i}{1}, s(2)*m{i}{2}, s(3)*m{i}{3}};
end
end

function [G, nd] = nodo_cilindro_estatico(G, m_cil, p0, p1, r, color, nombre)
L = norm(p1 - p0);
[G, mi] = glb_malla(G, escalar_mallas(m_cil, [r r L]), color, nombre);
[G, nd] = glb_nodo(G, mi, p0, quat_z_a(p1 - p0), nombre);
end

function q = rot2quat(R)
% quaternion [x y z w] of a rotation matrix
tr = trace(R);
if tr > 0
    S = sqrt(tr + 1) * 2;
    q = [(R(3,2)-R(2,3))/S; (R(1,3)-R(3,1))/S; (R(2,1)-R(1,2))/S; S/4];
elseif R(1,1) > R(2,2) && R(1,1) > R(3,3)
    S = sqrt(1 + R(1,1) - R(2,2) - R(3,3)) * 2;
    q = [S/4; (R(1,2)+R(2,1))/S; (R(1,3)+R(3,1))/S; (R(3,2)-R(2,3))/S];
elseif R(2,2) > R(3,3)
    S = sqrt(1 + R(2,2) - R(1,1) - R(3,3)) * 2;
    q = [(R(1,2)+R(2,1))/S; S/4; (R(2,3)+R(3,2))/S; (R(1,3)-R(3,1))/S];
else
    S = sqrt(1 + R(3,3) - R(1,1) - R(2,2)) * 2;
    q = [(R(1,3)+R(3,1))/S; (R(2,3)+R(3,2))/S; S/4; (R(2,1)-R(1,2))/S];
end
q = q / norm(q);
end

function q = quat_z_a(d)
% quaternion [x y z w] taking the z axis to direction d (shortest arc)
d = d / max(norm(d), eps);
c = d(3);
if c < -1 + 1e-9
    q = [1; 0; 0; 0];
else
    v = cross([0;0;1], d);
    q = [v; 1 + c];
    q = q / norm(q);
end
end

%% =========================================================================
%  Binary glTF 2.0 writer
%% =========================================================================
function G = glb_nuevo()
G.bin = uint8([]);
G.bufferViews = {}; G.accessors = {}; G.meshes = {}; G.materials = {};
G.nodes = {}; G.samplers = {}; G.channels = {};
end

function [G, ia] = glb_accessor(G, data, ctype, tipo, target, minmax)
% data: N x c (c = 1, 3 or 4)
switch ctype
    case 5126, raw = typecast(single(reshape(data', 1, [])), 'uint8');
    case 5125, raw = typecast(uint32(reshape(data', 1, [])), 'uint8');
end
off = numel(G.bin);
G.bin = [G.bin, raw, zeros(1, mod(-numel(raw), 4), 'uint8')];
bv = struct('buffer', 0, 'byteOffset', off, 'byteLength', numel(raw));
if ~isempty(target), bv.target = target; end
G.bufferViews{end+1} = bv;
ac = struct('bufferView', numel(G.bufferViews) - 1, 'componentType', ctype, ...
            'count', size(data,1), 'type', tipo);
if minmax
    ac.min = num2cell(double(min(data, [], 1)));
    ac.max = num2cell(double(max(data, [], 1)));
end
G.accessors{end+1} = ac;
ia = numel(G.accessors) - 1;
end

function [G, im] = glb_material(G, color, nombre)
% glTF uses LINEAR colour: converted from sRGB (as seen in MATLAB)
lin = [color(1:3).^2.2, color(4)];
pbr = struct('baseColorFactor', lin(:)', 'metallicFactor', 0.1, 'roughnessFactor', 0.6);
mat = struct('name', nombre, 'pbrMetallicRoughness', pbr, 'doubleSided', true);
if color(4) < 1, mat.alphaMode = 'BLEND'; end
G.materials{end+1} = mat;
im = numel(G.materials) - 1;
end

function [G, imesh] = glb_malla(G, rejillas, color, nombre)
% rejillas: cell of {X,Y,Z} grids (as in surf) -> triangles with normals
V = []; F = [];
for r = 1:numel(rejillas)
    X = rejillas{r}{1}; Y = rejillas{r}{2}; Z = rejillas{r}{3};
    [nr, nc] = size(X);
    base = size(V, 1);
    V = [V; X(:) Y(:) Z(:)]; %#ok<AGROW>
    [I, J] = ndgrid(1:nr-1, 1:nc-1);
    a = sub2ind([nr nc], I(:), J(:));      b = sub2ind([nr nc], I(:)+1, J(:));
    c = sub2ind([nr nc], I(:)+1, J(:)+1);  d = sub2ind([nr nc], I(:), J(:)+1);
    F = [F; base + [a b c; a c d]]; %#ok<AGROW>
end
% remove degenerate triangles (sphere poles, caps)
e1 = V(F(:,2),:) - V(F(:,1),:);  e2 = V(F(:,3),:) - V(F(:,1),:);
An = cross(e1, e2, 2);
F = F(sqrt(sum(An.^2, 2)) > 1e-12, :);
An = An(sqrt(sum(An.^2, 2)) > 1e-12, :);
% per-vertex normals (average of the faces)
Nv = zeros(size(V));
for k = 1:3
    for c = 1:3
        Nv(:,c) = Nv(:,c) + accumarray(F(:,k), An(:,c), [size(V,1) 1]);
    end
end
nn = sqrt(sum(Nv.^2, 2));
sin_cara = nn < eps;                        % vertices without faces (degenerate poles)
Nv(sin_cara, :) = repmat([0 0 1], sum(sin_cara), 1);
nn(sin_cara) = 1;
Nv = Nv ./ repmat(nn, 1, 3);

[G, ipos] = glb_accessor(G, V, 5126, 'VEC3', 34962, true);
[G, inor] = glb_accessor(G, Nv, 5126, 'VEC3', 34962, false);
[G, iind] = glb_accessor(G, reshape((F - 1)', [], 1), 5125, 'SCALAR', 34963, false);
[G, imat] = glb_material(G, color, nombre);
prim = struct('attributes', struct('POSITION', ipos, 'NORMAL', inor), ...
              'indices', iind, 'material', imat, 'mode', 4);
G.meshes{end+1} = struct('name', nombre, 'primitives', {{prim}});
imesh = numel(G.meshes) - 1;
end

function [G, imesh] = glb_linea(G, P, color, nombre)
[G, ipos] = glb_accessor(G, P', 5126, 'VEC3', 34962, true);
[G, imat] = glb_material(G, color, nombre);
prim = struct('attributes', struct('POSITION', ipos), 'material', imat, 'mode', 3);
G.meshes{end+1} = struct('name', nombre, 'primitives', {{prim}});
imesh = numel(G.meshes) - 1;
end

function [G, nd] = glb_nodo(G, imesh, p, q, nombre)
nodo = struct('name', nombre, 'mesh', imesh, 'translation', p(:)');
if ~isempty(q), nodo.rotation = q(:)'; end
G.nodes{end+1} = nodo;
nd = numel(G.nodes) - 1;
end

function G = glb_animar(G, nd, tk, P, Q)
[G, it] = glb_accessor(G, tk(:), 5126, 'SCALAR', [], true);
[G, ip] = glb_accessor(G, P', 5126, 'VEC3', [], false);
G.samplers{end+1} = struct('input', it, 'output', ip, 'interpolation', 'LINEAR');
G.channels{end+1} = struct('sampler', numel(G.samplers) - 1, ...
                           'target', struct('node', nd, 'path', 'translation'));
if ~isempty(Q)
    [G, iq] = glb_accessor(G, Q', 5126, 'VEC4', [], false);
    G.samplers{end+1} = struct('input', it, 'output', iq, 'interpolation', 'LINEAR');
    G.channels{end+1} = struct('sampler', numel(G.samplers) - 1, ...
                               'target', struct('node', nd, 'path', 'rotation'));
end
end

function bytes = glb_escribir(G, iraiz, fichero)
J = struct();
J.asset = struct('version', '2.0', 'generator', 'exportar_glb.m (proyecto ACR UC3M)');
J.scene = 0;
J.scenes = {struct('nodes', {{iraiz}})};
J.nodes = G.nodes;
J.meshes = G.meshes;
J.materials = G.materials;
J.accessors = G.accessors;
J.bufferViews = G.bufferViews;
J.buffers = {struct('byteLength', numel(G.bin))};
if ~isempty(G.channels)
    J.animations = {struct('name', 'simulacion', 'samplers', {G.samplers}, 'channels', {G.channels})};
end
txt = uint8(jsonencode(J));
txt = [txt, uint8(32*ones(1, mod(-numel(txt), 4)))];     % padding with spaces
bin = G.bin;
total = 12 + 8 + numel(txt) + 8 + numel(bin);
bytes = [typecast(uint32([1179937895 2 total]), 'uint8'), ...   % 'glTF', version 2
         typecast(uint32([numel(txt) 1313821514]), 'uint8'), txt, ...   % JSON chunk
         typecast(uint32([numel(bin) 5130562]), 'uint8'), bin];         % BIN chunk
fid = fopen(fichero, 'w');
fwrite(fid, bytes, 'uint8');
fclose(fid);
end

%% =========================================================================
%  HTML viewer (model-viewer)
%% =========================================================================
function escribir_html(fichero, bytes, titulo)
[d, nombre] = fileparts(fichero);
if isempty(titulo), titulo = nombre; end
b64 = matlab.net.base64encode(bytes);
html = sprintf(['<!doctype html>\n<html lang="en"><head><meta charset="utf-8">\n' ...
 '<meta name="viewport" content="width=device-width, initial-scale=1">\n' ...
 '<title>%s</title>\n' ...
 '<script type="module" src="https://unpkg.com/@google/model-viewer@3.5.0/dist/model-viewer.min.js"></script>\n' ...
 '<style>html,body{margin:0;height:100%%;font-family:sans-serif;background:#f4f4f4}' ...
 'model-viewer{width:100%%;height:calc(100%% - 48px)}' ...
 '#barra{height:48px;display:flex;gap:12px;align-items:center;padding:0 16px;background:#fff;border-bottom:1px solid #ddd}' ...
 'button{padding:6px 14px}</style></head><body>\n' ...
 '<div id="barra"><b>%s</b><button id="play">Pause</button>' ...
 '<label>Speed <select id="vel"><option>0.25</option><option>0.5</option><option selected>1</option><option>2</option></select></label>' ...
 '<span style="color:#666">Drag to rotate &middot; wheel to zoom &middot; right click to pan</span></div>\n' ...
 '<model-viewer id="mv" src="data:model/gltf-binary;base64,%s" camera-controls autoplay ' ...
 'shadow-intensity="0.6" exposure="1.1" camera-orbit="-60deg 70deg auto" interaction-prompt="none"></model-viewer>\n' ...
 '<script>const mv=document.getElementById("mv"),b=document.getElementById("play");' ...
 'b.onclick=()=>{if(mv.paused){mv.play();b.textContent="Pause"}else{mv.pause();b.textContent="Play"}};' ...
 'document.getElementById("vel").onchange=e=>{mv.timeScale=parseFloat(e.target.value)};</script>\n' ...
 '</body></html>\n'], titulo, titulo, b64);
fid = fopen(fullfile(d, [nombre '.html']), 'w');
fwrite(fid, html, 'char');
fclose(fid);
end
