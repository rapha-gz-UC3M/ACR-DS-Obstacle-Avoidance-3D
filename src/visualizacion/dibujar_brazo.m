function h = dibujar_brazo(robot, q, color, grosor)
%DIBUJAR_BRAZO Lightweight drawing of the arm (links + joints + gripper).
%
%   h = dibujar_brazo(robot, q, color, grosor)
%
%   Used for the static figures with several overlaid postures
%   (robot.plot from the toolbox only allows one graphical robot per figure).
%   For the animation robot.plot / robot.animate is used (see animar_simulacion).

if nargin < 3, color = [1 0.55 0.1]; end
if nargin < 4, grosor = 5; end
[~, O] = puntos_brazo(robot, q, 1);
n = robot.n;
h = plot3(O(1,1:n+1), O(2,1:n+1), O(3,1:n+1), '-', 'Color', color, 'LineWidth', grosor);
hold on
h = [h, plot3(O(1,2:n+1), O(2,2:n+1), O(3,2:n+1), 'o', 'MarkerSize', 5, ...
              'MarkerFaceColor', 0.7*[1 1 1], 'MarkerEdgeColor', 0.3*[1 1 1])];
% tool
h = [h, plot3(O(1,n+1:n+2), O(2,n+1:n+2), O(3,n+1:n+2), '-', 'Color', 0.3*[1 1 1], 'LineWidth', 3)];
% base
h = [h, plot3(O(1,1), O(2,1), O(3,1), 's', 'MarkerSize', 12, 'MarkerFaceColor', 0.4*[1 1 1], 'MarkerEdgeColor', 'k')];
end
