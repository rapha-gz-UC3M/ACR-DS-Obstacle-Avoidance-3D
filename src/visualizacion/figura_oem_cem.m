function res = figura_oem_cem(f, att, obs, X0, v_max, T_max)
%FIGURA_OEM_CEM Compara la matriz de modulacion ortogonal (OEM) con la
%   basada en el centro / punto de referencia (CEM), como en las
%   diapositivas 20-22 de la sesion "Obstacle Avoidance applied to DS".
%
%   res = figura_oem_cem(f, att, obs, X0, v_max, T_max)
%
%   OEM: E = [n e1 e2]. Sobre la cara plana de un elipsoide alargado
%        perpendicular al flujo, el campo modulado desliza hacia el punto
%        donde f es paralelo a n y se queda alli: aparece una region de
%        minimos locales y algunas trayectorias no llegan al atractor.
%   CEM: E = [r e1 e2], r desde el punto de referencia. Converge todo
%        salvo un conjunto de medida nula (la linea de silla).
%
%   Las trayectorias que no llegan al atractor en T_max se marcan con x.
%   res.(OEM|CEM): numero de trayectorias que convergen.

if nargin < 6, T_max = 30; end
metodos = {'OEM', 'CEM'};
titulos = {'OEM: E = [n, e_1, e_2] (ortogonal)', 'CEM: E = [r, e_1, e_2] (punto de referencia)'};
n0 = size(X0, 2);
figure('Name', 'OEM vs CEM', 'Color', 'w', 'Position', [60 80 1350 600]);
for m = 1:2
    op = struct('metodo', metodos{m});
    ds = @(x,t) ds_modulado(x, t, f, obs, v_max, op);
    subplot(1,2,m); hold on; grid on;
    dibujar_obstaculo(obs, 0, 0.8, true);
    nc = 0;
    for i = 1:n0
        X = integrar_ds(ds, X0(:,i), 0.02, T_max, att, 0.005);
        ok = norm(X(:,end) - att) < 0.01;
        nc = nc + ok;
        if ok, col = [0.15 0.35 0.85]; else, col = [0.85 0.1 0.1]; end
        plot3(X(1,:), X(2,:), X(3,:), '-', 'Color', col, 'LineWidth', 1.4);
        plot3(X0(1,i), X0(2,i), X0(3,i), 'o', 'MarkerSize', 4, 'MarkerFaceColor', col, 'MarkerEdgeColor', 'none');
        if ~ok
            plot3(X(1,end), X(2,end), X(3,end), 'x', 'Color', [0.85 0.1 0.1], 'MarkerSize', 12, 'LineWidth', 2.5);
        end
    end
    plot3(att(1), att(2), att(3), 'kp', 'MarkerSize', 18, 'MarkerFaceColor', 'y');
    axis equal; xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
    d = att - mean(X0, 2);
    view(atan2d(d(2), d(1)) - 120, 30);
    camlight headlight; lighting gouraud;
    title({titulos{m}, sprintf('%d de %d trayectorias llegan al atractor en %g s', nc, n0, T_max)});
    res.(metodos{m}) = nc;
    fprintf('  %s: %d de %d trayectorias convergen\n', metodos{m}, nc, n0);
end
end
