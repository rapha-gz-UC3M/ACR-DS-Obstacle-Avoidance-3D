function model = learn_lpvds_3D(Data, Data_sh, att, opts)
%LEARN_LPVDS_3D Aprende un LPV-DS 3D globalmente estable (Figueroa & Billard 2018)
%   usando exactamente las herramientas de la practica (phys-gmm + ds-opt).
%
%   model = learn_lpvds_3D(Data, Data_sh, att, opts)
%
%   Pasos:
%     1) GMM sobre las posiciones  -> fit_gmm   (PC-GMM, BIC o K manual)
%     2) Dilatacion de covarianzas -> adjust_Covariances
%     3) Matriz P de la funcion de Lyapunov (solo P-QLF) -> learn_wsaqf
%     4) Optimizacion SDP de A_k, b_k -> optimize_lpv_ds_from_data
%           QLF  : A_k' + A_k < 0
%           P-QLF: A_k' P + P A_k < Q_k,  Q_k < 0
%        con b_k = -A_k x*  (el atractor es punto de equilibrio)
%
%   opts (struct, todos opcionales)
%     .gmm_type     0 = PC-GMM (por defecto), 1 = EM + BIC, 2 = CRP-GMM
%     .fixed_K      K fijo si gmm_type = 1 (vacio = seleccion por BIC)
%     .samplerIter  iteraciones del muestreador de Gibbs (PC-GMM)
%     .constr_type  0 = QLF, 2 = P-QLF (por defecto)
%     .rel_dilation factor de dilatacion relativo de covarianzas (0.75 en 3D)
%
%   model: struct con ds_gmm, A_k, b_k, P, att, constr_type y el handle
%          model.f = @(x) f(x)  (x de 3xN, devuelve 3xN)

if nargin < 4, opts = struct(); end
opts = set_default(opts, 'gmm_type', 0);
opts = set_default(opts, 'fixed_K', []);
opts = set_default(opts, 'maxK', 10);
opts = set_default(opts, 'samplerIter', 40);
opts = set_default(opts, 'constr_type', 2);
opts = set_default(opts, 'rel_dilation', 0.75);
opts = set_default(opts, 'gmm_sub_sample', 2);

M = size(Data,1)/2;
Xi_ref     = Data(1:M,:);
Xi_dot_ref = Data(M+1:end,:);

%% 1) GMM
est_options = struct();
est_options.type          = opts.gmm_type;
est_options.maxK          = opts.maxK;
est_options.fixed_K       = opts.fixed_K;
est_options.samplerIter   = opts.samplerIter;
est_options.do_plots      = 0;
est_options.sub_sample    = opts.gmm_sub_sample;
est_options.estimate_l    = 1;
est_options.l_sensitivity = 2;
est_options.length_scale  = [];

[Priors, Mu, Sigma] = fit_gmm(Xi_ref, Xi_dot_ref, est_options);
ds_gmm = struct('Mu', Mu, 'Sigma', Sigma, 'Priors', Priors);

%% 2) Dilatacion de covarianzas (recomendado en ds-opt para 3D)
ds_gmm.Sigma = adjust_Covariances(ds_gmm.Priors, ds_gmm.Sigma, 1, opts.rel_dilation);
fprintf('GMM: K = %d gaussianas\n', numel(ds_gmm.Priors));

%% 3) Matriz P de la funcion de Lyapunov
constr_type = opts.constr_type;
P = eye(M);
if constr_type == 2
    try
        % Igual que gui_lpvDS: datos desplazados al origen
        Vxf = learn_wsaqf(Data_sh);
        P = Vxf.P(:,:,1);   % (traza(P) = 1 por construccion en learn_wsaqf)
    catch err
        % Sin Optimization Toolbox (fmincon) no se puede aprender P.
        % Se mantiene la formulacion P-QLF (resuelta con PENLAB, que va
        % incluido) pero con P = I, que equivale a la restriccion QLF.
        warning('learn_wsaqf ha fallado (%s). Se usa P = I.', err.message);
        P = eye(M);
    end
end

%% 4) Optimizacion de A_k y b_k
[A_k, b_k] = optimize_lpv_ds_from_data(Data, att, constr_type, ds_gmm, P, 0);

%% Comprobacion de estabilidad (condicion suficiente de Lyapunov)
K = numel(ds_gmm.Priors);
stable = true(1,K);
for k = 1:K
    if constr_type == 0
        stable(k) = all(eig(A_k(:,:,k)' + A_k(:,:,k)) < 0);
    else
        Qk = A_k(:,:,k)'*P + P*A_k(:,:,k);
        stable(k) = all(eig(Qk + Qk') < 0);
    end
end
if all(stable)
    fprintf('Estabilidad: todas las A_k cumplen la condicion de Lyapunov.\n');
else
    warning('Estabilidad: %d de %d componentes NO cumplen la condicion.', sum(~stable), K);
end

%% Salida
model = struct();
model.ds_gmm      = ds_gmm;
model.A_k         = A_k;
model.b_k         = b_k;
model.P           = P;
model.att         = att;
model.constr_type = constr_type;
model.stable      = stable;
model.f           = @(x) lpv_ds(x, ds_gmm, A_k, b_k);
end

function s = set_default(s, name, val)
if ~isfield(s, name) || (isempty(s.(name)) && ~isempty(val))
    s.(name) = val;
end
end
