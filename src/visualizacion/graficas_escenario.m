function fig = graficas_escenario(robot, res, ref, att, titulo)
%GRAFICAS_ESCENARIO Figura resumen de una simulacion dinamica.
%
%   fig = graficas_escenario(robot, res, ref, att, titulo)
%
%   res : salida de simular_robot_ds
%   ref : trayectoria nominal (3xN) del DS SIN obstaculos (referencia), o []
%
%   Paneles:  escena 3D | distancias a obstaculos | convergencia (Lyapunov)
%                       | velocidades             | pares articulares

obs = res.obstaculos;
K = numel(obs);
t = res.t;
col = lines(max(K,3));

fig = figure('Name', titulo, 'Color', 'w', 'Position', [40 40 1450 780]);

%% Escena 3D
subplot(2,3,[1 4]); hold on; grid on; box on
for k = 1:K
    if ~isempty(obs(k).mov) || any(obs(k).vel ~= 0) || any(obs(k).w ~= 0)
        % obstaculo movil: posiciones inicial (tenue) y final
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
% posturas del robot a lo largo del movimiento
idx = round(linspace(1, numel(t), 5));
grises = linspace(0.75, 0.15, numel(idx));
for i = 1:numel(idx)
    dibujar_brazo(robot, res.q(:,idx(i))', [1 0.55 0.1]*(1-grises(i)) + grises(i)*[1 1 1]*0.9, 4);
end
plot3(att(1), att(2), att(3), 'kp', 'MarkerSize', 16, 'MarkerFaceColor', 'y');
plot3(res.x(1,1), res.x(2,1), res.x(3,1), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
% perturbacion externa
iF = find(sqrt(sum(res.Fext.^2,1)) > 0);
if ~isempty(iF)
    i0 = iF(1);
    % flecha que llega al efector en la direccion de la fuerza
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

%% Distancias
subplot(2,3,2); hold on; grid on; box on
leg = {};
for k = 1:K
    plot(t, 100*res.dist_ee(k,:), '-', 'Color', col(k,:), 'LineWidth', 2);
    plot(t, 100*res.dist_arm(k,:), '--', 'Color', col(k,:), 'LineWidth', 1.5);
    leg = [leg, {sprintf('pinza - %s', obs(k).nombre), sprintf('brazo - %s', obs(k).nombre)}]; %#ok<AGROW>
end
plot(t, zeros(size(t)), 'k-', 'LineWidth', 1);
ylabel('distancia a la superficie [cm]'); xlabel('t [s]');
title('Holgura con los obstaculos (< 0 = colision)');
legend(leg, 'Location', 'best');
yl = ylim; ylim([min(-2, yl(1)) min(yl(2), 40)]);

%% Convergencia
subplot(2,3,3); hold on; grid on; box on
err = sqrt(sum((res.x - repmat(att,1,numel(t))).^2, 1));
semilogy(t, 100*err, 'b-', 'LineWidth', 2);
semilogy(t, res.V / max(res.V(1), eps) * 100*err(1), 'r--', 'LineWidth', 1.5);
th = sqrt(sum(res.e_o.^2, 1)) * 180/pi;
semilogy(t, max(th, 1e-3), 'g-', 'LineWidth', 1.5);
set(gca, 'YScale', 'log');
legend({'|x - x^*| [cm]', 'V(x) normalizada', '\theta orientacion [grados]'}, 'Location', 'best');
xlabel('t [s]'); title('Convergencia en posicion y orientacion (SE(3))');

%% Velocidades
subplot(2,3,5); hold on; grid on; box on
plot(t, sqrt(sum(res.f_nom.^2,1)), ':', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
plot(t, sqrt(sum(res.f.^2,1)), 'r-', 'LineWidth', 1.5);
plot(t, sqrt(sum(res.xd.^2,1)), 'b-', 'LineWidth', 2);
leg = {'|f(x)| DS nominal', '|f_{mod}(x)| deseada', '|dx/dt| real'};
if ~isempty(iF)
    plot(t, sqrt(sum(res.Fext.^2,1))/100, 'm-', 'LineWidth', 1.5);
    leg = [leg, {'|F_{ext}| / 100 [N]'}];
end
xlabel('t [s]'); ylabel('[m/s]'); title('Seguimiento de velocidad del DS');
legend(leg, 'Location', 'best');

%% Pares (control pasivo) o velocidades articulares (control cinematico)
subplot(2,3,6); hold on; grid on; box on
if strcmp(res.control, 'cinematico')
    plot(t, (res.qd ./ repmat(res.qd_max, 1, numel(t)))', 'LineWidth', 1.2);
    plot(t, ones(size(t)), 'k--', t, -ones(size(t)), 'k--');
    xlabel('t [s]'); ylabel('dq_i/dt / dq_{i,max}');
    title(sprintf('Velocidades articulares / limite real (saturado %.0f %% del tiempo)', 100*mean(res.sat)));
    ylim([-1.1 1.1]);
else
    plot(t, res.tau', 'LineWidth', 1.2);
    xlabel('t [s]'); ylabel('\tau [N m]'); title('Pares articulares (saturados a los limites reales)');
end
legend(arrayfun(@(i) sprintf('q_%d', i), 1:robot.n, 'UniformOutput', false), ...
    'Location', 'eastoutside');
end
