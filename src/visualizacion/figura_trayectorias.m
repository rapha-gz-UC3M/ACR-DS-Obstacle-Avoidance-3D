function resumen = figura_trayectorias(f, att, obstaculos, x0s, etiquetas, v_max, titulo, opciones)
%FIGURA_TRAYECTORIAS Nominal DS vs modulated DS from several starting points (requirement 2.4).
%
%   resumen = figura_trayectorias(f, att, obstaculos, x0s, etiquetas, v_max, titulo, opciones)
%
%   opciones: (optional) passed on to ds_modulado (e.g. .metodo = 'OEM').
%
%   Draws in 3D: attractor, obstacle surfaces (and their margin), the
%   trajectories of the UNMODULATED DS (dashed) and the MODULATED one (solid)
%   from each point in x0s, and a side view. Returns, for each
%   trajectory, the minimum of Gamma (real) and whether it reaches the attractor.

if nargin < 8, opciones = struct(); end
ds_nom = @(x,t) ds_modulado(x, t, f, [], v_max);
ds_mod = @(x,t) ds_modulado(x, t, f, obstaculos, v_max, opciones);
n0 = size(x0s, 2);
col = lines(n0);
resumen = struct('etiqueta', etiquetas, 'Gmin_nom', 0, 'Gmin_mod', 0, 'llega', false);

figure('Name', titulo, 'Color', 'w', 'Position', [70 70 1350 600]);
for vista = 1:2
    subplot(1,2,vista); hold on; grid on;
    for k = 1:numel(obstaculos), dibujar_obstaculo(obstaculos(k), 0, 0.75, true); end
end
hl = zeros(1, n0);
for i = 1:n0
    Xn = integrar_ds(ds_nom, x0s(:,i), 0.01, 40, att, 0.005);
    Xm = integrar_ds(ds_mod, x0s(:,i), 0.01, 40, att, 0.005);
    Gn = inf; Gm = inf;
    for k = 1:numel(obstaculos)
        Gn = min(Gn, min(gamma_obstaculo(Xn, obstaculos(k), 0, false)));
        Gm = min(Gm, min(gamma_obstaculo(Xm, obstaculos(k), 0, false)));
    end
    resumen(i).Gmin_nom = Gn;
    resumen(i).Gmin_mod = Gm;
    resumen(i).llega = norm(Xm(:,end) - att) < 0.01;
    for vista = 1:2
        subplot(1,2,vista);
        plot3(Xn(1,:), Xn(2,:), Xn(3,:), '--', 'Color', 0.6*col(i,:) + 0.4, 'LineWidth', 1);
        h = plot3(Xm(1,:), Xm(2,:), Xm(3,:), '-', 'Color', col(i,:), 'LineWidth', 2.2);
        plot3(x0s(1,i), x0s(2,i), x0s(3,i), 'o', 'MarkerSize', 7, ...
              'MarkerFaceColor', col(i,:), 'MarkerEdgeColor', 'k');
        if vista == 1, hl(i) = h; end
    end
end
for vista = 1:2
    subplot(1,2,vista);
    plot3(att(1), att(2), att(3), 'kp', 'MarkerSize', 18, 'MarkerFaceColor', 'y');
    axis equal; xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
    camlight headlight; lighting gouraud;
end
subplot(1,2,1); view(-140, 22);
title({titulo, 'Nominal DS: dashed | Modulated DS: solid'});
legend(hl, etiquetas, 'Location', 'eastoutside');
% side view perpendicular to the mean start -> attractor direction
d = att - mean(x0s, 2);
subplot(1,2,2); view(atan2d(d(2), d(1)) + 90, 0);
title('Side view');

fprintf('%s\n', titulo);
for i = 1:n0
    fprintf('  %-14s  Gamma min: nominal %6.2f | modulated %6.2f | reaches the attractor: %d\n', ...
        etiquetas{i}, resumen(i).Gmin_nom, resumen(i).Gmin_mod, resumen(i).llega);
end
end
