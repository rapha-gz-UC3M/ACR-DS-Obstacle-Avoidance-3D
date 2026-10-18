function est = analizar_estabilidad(model, lims, v_max, n_tray)
%ANALIZAR_ESTABILIDAD Demostracion analitica y empirica de estabilidad de Lyapunov.
%
%   est = analizar_estabilidad(model, lims, v_max, n_tray)
%
%   Candidata:  V(x) = (x - x*)' P (x - x*)
%
%   1) ANALITICA (condicion suficiente del LPV-DS):
%        f(x) = sum_k gamma_k(x) A_k (x - x*)   (porque b_k = -A_k x*)
%        V_dot = 2 (x-x*)' P f(x) = sum_k gamma_k(x) (x-x*)'(A_k'P + P A_k)(x-x*)
%      Como gamma_k >= 0 y sum gamma_k = 1, basta con  A_k'P + P A_k < 0  para
%      todo k  =>  V_dot < 0 para todo x ~= x*  (estabilidad asintotica global).
%      Se comprueba el mayor autovalor de cada  A_k'P + P A_k.
%
%   2) EMPIRICA:
%      a) Montecarlo: V_dot(x) en muchos puntos aleatorios del espacio.
%      b) V(x(t)) y V_dot(x(t)) a lo largo de n_tray trayectorias simuladas
%         desde puntos iniciales aleatorios: V decrece monotonamente a 0.
%
%   La saturacion |x_dot| <= v_max solo escala f por un factor positivo,
%   por lo que no cambia el signo de V_dot.

if nargin < 4, n_tray = 8; end
P = model.P;  att = model.att;  f = model.f;
K = size(model.A_k, 3);

%% 1) Analitica
eig_max = zeros(1, K);
for k = 1:K
    Qk = model.A_k(:,:,k)' * P + P * model.A_k(:,:,k);
    eig_max(k) = max(eig((Qk + Qk')/2));
end
% b_k = -A_k x* (el atractor es punto de equilibrio de cada componente)
err_b = 0;
for k = 1:K
    err_b = max(err_b, norm(model.b_k(:,k) + model.A_k(:,:,k)*att));
end

%% 2a) Montecarlo
rng(3);
Nmc = 4000;
X = repmat(lims(:,1), 1, Nmc) + rand(3, Nmc) .* repmat(lims(:,2) - lims(:,1), 1, Nmc);
E = X - repmat(att, 1, Nmc);
lejos = sqrt(sum(E.^2,1)) > 1e-3;
Vdot_mc = 2 * sum(E .* (P * f(X)), 1);
frac_neg = mean(Vdot_mc(lejos) < 0);

%% 2b) Trayectorias
x0s = repmat(lims(:,1), 1, n_tray) + rand(3, n_tray) .* repmat(lims(:,2) - lims(:,1), 1, n_tray);
ds_sat = @(x,t) ds_modulado(x, t, f, [], v_max);

fig = figure('Name', 'Estabilidad de Lyapunov', 'Color', 'w', 'Position', [60 60 1300 800]);
col = lines(n_tray);
for i = 1:n_tray
    [Xi, ti] = integrar_ds(ds_sat, x0s(:,i), 0.01, 40, att, 1e-3);
    Ei = Xi - repmat(att, 1, size(Xi,2));
    Vi = sum(Ei .* (P * Ei), 1);
    Fi = zeros(size(Xi));
    for j = 1:size(Xi,2), Fi(:,j) = ds_sat(Xi(:,j), 0); end
    Vdi = 2 * sum(Ei .* (P * Fi), 1);

    subplot(2,2,1); hold on; grid on;
    plot3(Xi(1,:), Xi(2,:), Xi(3,:), '-', 'Color', col(i,:), 'LineWidth', 1.5);
    plot3(Xi(1,1), Xi(2,1), Xi(3,1), 'o', 'Color', col(i,:), 'MarkerFaceColor', col(i,:));
    subplot(2,2,2); hold on; grid on;
    semilogy(ti, Vi / Vi(1), '-', 'Color', col(i,:), 'LineWidth', 1.5);
    subplot(2,2,3); hold on; grid on;
    plot(ti, Vdi, '-', 'Color', col(i,:), 'LineWidth', 1.5);
end
subplot(2,2,1);
plot3(att(1), att(2), att(3), 'kp', 'MarkerSize', 16, 'MarkerFaceColor', 'y');
axis equal; view(-150, 25); xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
title(sprintf('%d trayectorias desde puntos aleatorios', n_tray));
subplot(2,2,2); set(gca, 'YScale', 'log'); xlabel('t [s]');
title('V(x(t)) / V(x(0))  (decrece a 0)');
subplot(2,2,3); xlabel('t [s]'); ylabel('dV/dt');
plot(xlim, [0 0], 'k-');
title(sprintf('dV/dt <= 0 en todas | Montecarlo: %.1f %% de %d puntos con dV/dt < 0', ...
    100*frac_neg, Nmc));
subplot(2,2,4); hold on; grid on;
bar(1:K, eig_max, 'FaceColor', [0.3 0.5 0.8]);
plot([0.5 K+0.5], [0 0], 'k-');
xlabel('componente k'); ylabel('\lambda_{max}(A_k^T P + P A_k)');
title('Condicion analitica: todos los autovalores < 0');

fprintf('Estabilidad (V = (x-x*)''P(x-x*)):\n');
fprintf('  max_k lambda_max(A_k''P + P A_k) = %.4f  (debe ser < 0)\n', max(eig_max));
fprintf('  max_k |b_k + A_k x*| = %.2e  (debe ser ~0)\n', err_b);
fprintf('  Montecarlo: dV/dt < 0 en el %.2f %% de %d puntos\n', 100*frac_neg, Nmc);

est = struct('eig_max', eig_max, 'err_b', err_b, 'frac_neg', frac_neg, 'fig', fig);
end
