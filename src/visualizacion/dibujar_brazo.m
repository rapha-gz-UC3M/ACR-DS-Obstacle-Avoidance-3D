function h = dibujar_brazo(robot, q, color, grosor)
%DIBUJAR_BRAZO Dibujo ligero del brazo (eslabones + articulaciones + pinza).
%
%   h = dibujar_brazo(robot, q, color, grosor)
%
%   Se usa para las figuras estaticas con varias posturas superpuestas
%   (robot.plot de la toolbox solo admite un robot grafico por figura).
%   Para la animacion se usa robot.plot / robot.animate (ver animar_simulacion).

if nargin < 3, color = [1 0.55 0.1]; end
if nargin < 4, grosor = 5; end
[~, O] = puntos_brazo(robot, q, 1);
n = robot.n;
h = plot3(O(1,1:n+1), O(2,1:n+1), O(3,1:n+1), '-', 'Color', color, 'LineWidth', grosor);
hold on
h = [h, plot3(O(1,2:n+1), O(2,2:n+1), O(3,2:n+1), 'o', 'MarkerSize', 5, ...
              'MarkerFaceColor', 0.7*[1 1 1], 'MarkerEdgeColor', 0.3*[1 1 1])];
% herramienta
h = [h, plot3(O(1,n+1:n+2), O(2,n+1:n+2), O(3,n+1:n+2), '-', 'Color', 0.3*[1 1 1], 'LineWidth', 3)];
% base
h = [h, plot3(O(1,1), O(2,1), O(3,1), 's', 'MarkerSize', 12, 'MarkerFaceColor', 0.4*[1 1 1], 'MarkerEdgeColor', 'k')];
end
