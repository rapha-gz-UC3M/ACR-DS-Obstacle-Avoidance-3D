function model = learn_lpvds_3D(Data, Data_sh, att, opts)
%LEARN_LPVDS_3D Learns a globally stable 3D LPV-DS (Figueroa & Billard 2018)
%   using exactly the tools of the lab (phys-gmm + ds-opt).
%
%   model = learn_lpvds_3D(Data, Data_sh, att, opts)
%
%   Steps:
%     1) GMM on the positions      -> fit_gmm   (PC-GMM, BIC or manual K)
%     2) Covariance dilation       -> adjust_Covariances
%     3) P matrix of the Lyapunov function (P-QLF only) -> learn_wsaqf
%     4) SDP optimisation of A_k, b_k -> optimize_lpv_ds_from_data
%           QLF  : A_k' + A_k < 0
%           P-QLF: A_k' P + P A_k < Q_k,  Q_k < 0
%        with b_k = -A_k x*  (the attractor is an equilibrium point)
%
%   opts (struct, all optional)
%     .gmm_type     0 = PC-GMM (default), 1 = EM + BIC, 2 = CRP-GMM
%     .fixed_K      fixed K if gmm_type = 1 (empty = selection by BIC)
%     .samplerIter  iterations of the Gibbs sampler (PC-GMM)
%     .constr_type  0 = QLF, 2 = P-QLF (default)
%     .rel_dilation relative covariance dilation factor (0.75 in 3D)
%
%   model: struct with ds_gmm, A_k, b_k, P, att, constr_type and the handle
%          model.f = @(x) f(x)  (x is 3xN, returns 3xN)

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

%% 2) Covariance dilation (recommended in ds-opt for 3D)
ds_gmm.Sigma = adjust_Covariances(ds_gmm.Priors, ds_gmm.Sigma, 1, opts.rel_dilation);
fprintf('GMM: K = %d Gaussians\n', numel(ds_gmm.Priors));

%% 3) P matrix of the Lyapunov function
constr_type = opts.constr_type;
P = eye(M);
if constr_type == 2
    try
        % Same as gui_lpvDS: data shifted to the origin
        Vxf = learn_wsaqf(Data_sh);
        P = Vxf.P(:,:,1);   % (trace(P) = 1 by construction in learn_wsaqf)
    catch err
        % Without the Optimization Toolbox (fmincon) P cannot be learned.
        % The P-QLF formulation is kept (solved with PENLAB, which is
        % included) but with P = I, which is equivalent to the QLF constraint.
        warning('learn_wsaqf failed (%s). Using P = I.', err.message);
        P = eye(M);
    end
end

%% 4) Optimisation of A_k and b_k
[A_k, b_k] = optimize_lpv_ds_from_data(Data, att, constr_type, ds_gmm, P, 0);

%% Stability check (sufficient Lyapunov condition)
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
    fprintf('Stability: all A_k satisfy the Lyapunov condition.\n');
else
    warning('Stability: %d of %d components do NOT satisfy the condition.', sum(~stable), K);
end

%% Output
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
