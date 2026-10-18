function h = dibujar_brazo_solido(robot, q, h)
%DIBUJAR_BRAZO_SOLIDO Brazo en 3D con eslabones cilindricos y articulaciones esfericas.
%
%   h = dibujar_brazo_solido(robot, q)      -> crea los graficos
%   h = dibujar_brazo_solido(robot, q, h)   -> solo actualiza la postura (rapido,
%                                              para animaciones)
%
%   Los eslabones se dibujan con el radio real usado en la comprobacion de
%   colisiones (6 cm), asi la animacion muestra el volumen que se protege.

R_ESLABON = 0.06;  R_ARTIC = 0.065;  R_PINZA = 0.02;  R_PEDESTAL = 0.09;
naranja = [1 0.55 0.1];  gris = 0.75*[1 1 1];  oscuro = 0.3*[1 1 1];

[~, O] = puntos_brazo(robot, q, 1);     % O: base, sistemas 1..n, punta
n = robot.n;
% Segmentos: [punto inicial, punto final, radio, color]
segs = cell(0, 4);
segs(end+1,:) = {[O(1:2,1); 0], O(:,1), R_PEDESTAL, oscuro};     % pedestal
for j = 1:n
    if norm(O(:,j+1) - O(:,j)) > 1e-6
        segs(end+1,:) = {O(:,j), O(:,j+1), R_ESLABON, naranja}; %#ok<AGROW>
    end
end
segs(end+1,:) = {O(:,n+1), O(:,n+2), R_PINZA, oscuro};          % pinza
% Articulaciones (esferas en los origenes de los sistemas 1..n)
art = O(:, 2:n);

nuevo = nargin < 3 || isempty(h);
if nuevo
    h = struct('seg', [], 'art', []);
    hold on
end
[cx, cy, cz] = cylinder(1, 24);
for i = 1:size(segs,1)
    [X, Y, Z] = cilindro(segs{i,1}, segs{i,2}, segs{i,3}, cx, cy, cz);
    if nuevo
        h.seg(i) = surf(X, Y, Z, 'FaceColor', segs{i,4}, 'EdgeColor', 'none');
    else
        set(h.seg(i), 'XData', X, 'YData', Y, 'ZData', Z);
    end
end
[sx, sy, sz] = sphere(16);
for i = 1:size(art,2)
    X = art(1,i) + R_ARTIC*sx;  Y = art(2,i) + R_ARTIC*sy;  Z = art(3,i) + R_ARTIC*sz;
    if nuevo
        h.art(i) = surf(X, Y, Z, 'FaceColor', gris, 'EdgeColor', 'none');
    else
        set(h.art(i), 'XData', X, 'YData', Y, 'ZData', Z);
    end
end
end

function [X, Y, Z] = cilindro(p0, p1, r, cx, cy, cz)
v = p1 - p0;  L = norm(v);
ez = v / max(L, eps);
[~, i] = min(abs(ez)); a = zeros(3,1); a(i) = 1;
ex = cross(ez, a); ex = ex / norm(ex);  ey = cross(ez, ex);
P = [ex ey ez] * [r*cx(:)'; r*cy(:)'; L*cz(:)'] + repmat(p0, 1, numel(cx));
X = reshape(P(1,:), size(cx));  Y = reshape(P(2,:), size(cx));  Z = reshape(P(3,:), size(cx));
end
