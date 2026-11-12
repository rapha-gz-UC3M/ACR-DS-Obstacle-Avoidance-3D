function fig = graficas_escenario(robot, res, ref, att, titulo)
%GRAFICAS_ESCENARIO Summary figure of a robot simulation.
%
%   fig = graficas_escenario(robot, res, ref, att, titulo)
%
%   res : output of simular_robot_cinematico or simular_robot_ds
%   ref : nominal trajectory (3xN) of the DS WITHOUT obstacles (reference), or []
%
%   Panels:   3D scene | distances to obstacles | convergence (Lyapunov)
%                      | velocities             | joint velocities / torques

obs = res.obstaculos;
K = numel(obs);
t = res.t;
col = lines(max(K,3));

fig = figure('Name', titulo, 'Color', 'w', 'Position', [40 40 1450 780]);

%% 3D scene
subplot(2,3,[1 4]); hold on; grid on; box on
for k = 1:K
    if ~isempty(obs(k).mov) || any(obs(k).vel ~= 0) || any(obs(k).w ~= 0)
        % moving obstacle: initial (faint) and final positions
        dibujar_obstaculo(obs(k), t(1), 0.15, false);
        dibujar_obstaculo(obs(k), t(end), 0.8, true);
        C = zeros(3, numel(t));
        for i = 1:numel(t), C(:,i) = estado_obstaculo(obs(k), t(i)); end
        plot3(C(1,:), C(2,:), C(3,:), ':', 'Color', obs(k).color, 'LineWidth', 1.5);
    else
        dibujar_obstaculo(obs(k), 0, 0.8, true);
    end
end
if ~isempty(ref)
    plot3(ref(1,:), ref(2,:), ref(3,:), 'k--', 'LineWidth', 1.2);
end
plot3(res.x(1,:), res.x(2,:), res.x(3,:), 'b-', 'LineWidth', 2.5);
% robot postures along the motion
idx = round(linspace(1, numel(t), 5));
grises = linspace(0.75, 0.15, numel(idx));
for i = 1:numel(idx)
    dibujar_brazo(robot, res.q(:,idx(i))', [1 0.55 0.1]*(1-grises(i)) + grises(i)*[1 1 1]*0.9, 4);
end
plot3(att(1), att(2), att(3), 'kp', 'MarkerSize', 16, 'MarkerFaceColor', 'y');
plot3(res.x(1,1), res.x(2,1), res.x(3,1), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
% external disturbance
iF = find(sqrt(sum(res.Fext.^2,1)) > 0);
if ~isempty(iF)
    i0 = iF(1);
    % arrow reaching the end effector in the direction of the force
    Fd = res.Fext(:,i0) / norm(res.Fext(:,i0)) * 0.12;
    pa = res.x(:,i0) - Fd;
    plot3([pa(1) res.x(1,i0)], [pa(2) res.x(2,i0)], [pa(3) res.x(3,i0)], 'm-', 'LineWidth', 3);
    plot3(res.x(1,i0), res.x(2,i0), res.x(3,i0), 'mv', 'MarkerSize', 10, 'MarkerFaceColor', 'm');
    plot3(pa(1), pa(2), pa(3), 'mo', 'MarkerSize', 5);
end
axis equal; view(-150, 25);
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
title(titulo);
camlight headlight; lighting gouraud;

%% Distances
subplot(2,3,2); hold on; grid on; box on
leg = {};
for k = 1:K
    plot(t, 100*res.dist_ee(k,:), '-', 'Color', col(k,:), 'LineWidth', 2);
    plot(t, 100*res.dist_arm(k,:), '--', 'Color', col(k,:), 'LineWidth', 1.5);
    leg = [leg, {sprintf('gripper - %s', obs(k).nombre), sprintf('arm - %s', obs(k).nombre)}]; %#ok<AGROW>
end
plot(t, zeros(size(t)), 'k-', 'LineWidth', 1);
ylabel('distance to the surface [cm]'); xlabel('t [s]');
title('Clearance to the obstacles (< 0 = collision)');
legend(leg, 'Location', 'best');
yl = ylim; ylim([min(-2, yl(1)) min(yl(2), 40)]);

%% Convergence
subplot(2,3,3); hold on; grid on; box on
err = sqrt(sum((res.x - repmat(att,1,numel(t))).^2, 1));
semilogy(t, 100*err, 'b-', 'LineWidth', 2);
semilogy(t, res.V / max(res.V(1), eps) * 100*err(1), 'r--', 'LineWidth', 1.5);
th = sqrt(sum(res.e_o.^2, 1)) * 180/pi;
semilogy(t, max(th, 1e-3), 'g-', 'LineWidth', 1.5);
set(gca, 'YScale', 'log');
legend({'|x - x^*| [cm]', 'normalised V(x)', '\theta orientation [deg]'}, 'Location', 'best');
xlabel('t [s]'); title('Convergence in position and orientation (SE(3))');

%% Velocities
subplot(2,3,5); hold on; grid on; box on
plot(t, sqrt(sum(res.f_nom.^2,1)), ':', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
plot(t, sqrt(sum(res.f.^2,1)), 'r-', 'LineWidth', 1.5);
plot(t, sqrt(sum(res.xd.^2,1)), 'b-', 'LineWidth', 2);
leg = {'|f(x)| nominal DS', '|f_{mod}(x)| desired', '|dx/dt| actual'};
if ~isempty(iF)
    plot(t, sqrt(sum(res.Fext.^2,1))/100, 'm-', 'LineWidth', 1.5);
    leg = [leg, {'|F_{ext}| / 100 [N]'}];
end
xlabel('t [s]'); ylabel('[m/s]'); title('Tracking of the DS velocity');
legend(leg, 'Location', 'best');

%% Torques (passive control) or joint velocities (kinematic control)
subplot(2,3,6); hold on; grid on; box on
if strcmp(res.control, 'cinematico')
    plot(t, (res.qd ./ repmat(res.qd_max, 1, numel(t)))', 'LineWidth', 1.2);
    plot(t, ones(size(t)), 'k--', t, -ones(size(t)), 'k--');
    xlabel('t [s]'); ylabel('dq_i/dt / dq_{i,max}');
    title(sprintf('Joint velocities / real limit (saturated %.0f %% of the time)', 100*mean(res.sat)));
    ylim([-1.1 1.1]);
else
    plot(t, res.tau', 'LineWidth', 1.2);
    xlabel('t [s]'); ylabel('\tau [N m]'); title('Joint torques (saturated at the real limits)');
end
legend(arrayfun(@(i) sprintf('q_%d', i), 1:robot.n, 'UniformOutput', false), ...
    'Location', 'eastoutside');
end
