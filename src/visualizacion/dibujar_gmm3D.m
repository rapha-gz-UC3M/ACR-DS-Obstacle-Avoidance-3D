function h = dibujar_gmm3D(ds_gmm, color, alpha_cara)
%DIBUJAR_GMM3D Elipsoides (1 desviacion tipica) de las gaussianas del GMM.
if nargin < 2, color = [0.2 0.6 0.3]; end
if nargin < 3, alpha_cara = 0.15; end
[xs, ys, zs] = sphere(20);
h = [];
for k = 1:numel(ds_gmm.Priors)
    [V, L] = eig(ds_gmm.Sigma(:,:,k));
    A = V * sqrt(max(L, 0));
    P = A * [xs(:)'; ys(:)'; zs(:)'] + repmat(ds_gmm.Mu(:,k), 1, numel(xs));
    h = [h, surf(reshape(P(1,:), size(xs)), reshape(P(2,:), size(xs)), ...
                 reshape(P(3,:), size(xs)), 'FaceColor', color, ...
                 'EdgeColor', 'none', 'FaceAlpha', alpha_cara)]; %#ok<AGROW>
    hold on
    plot3(ds_gmm.Mu(1,k), ds_gmm.Mu(2,k), ds_gmm.Mu(3,k), '.', 'Color', color*0.6, 'MarkerSize', 18);
end
end
