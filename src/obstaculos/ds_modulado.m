function [x_dot, info] = ds_modulado(x, t, f, obstaculos, v_max, opciones)
%DS_MODULADO 3D obstacle avoidance by modulation of the DS.
%
%   [x_dot, info] = ds_modulado(x, t, f, obstaculos, v_max, opciones)
%
%   MATLAB port and 3D extension of obs_avoidance_interpolation_moving()
%   and compute_modulation_matrix() (linear_modulations.py, exercise 2,
%   L. Huber), based on Khansari-Zadeh & Billard (2012) and Huber, Billard
%   & Slotine (2019):
%
%   1) For each obstacle k:
%        - orthonormal basis [n, e1, e2]  (n = grad Gamma / |grad Gamma|)
%        - E_k = [r, e1, e2]   (CEM, default: r = direction from the
%                               reference point; not orthogonal)
%          E_k = [n, e1, e2]   (OEM: original orthogonal matrix)
%        - D_k = diag(1 - 1/Gamma^(1/rho),  1 + 1/Gamma^(1/rho) (x2))
%        - M_k = E_k D_k E_k^-1,    x_dot_k = M_k (f - x_dot_o)
%   2) Multiple obstacles: weighted interpolation of the modified
%      velocities, MAGNITUDE and DIRECTION separately (the direction is
%      interpolated in the "kappa space" tangent to the unit sphere around
%      f/|f|). Weights  w_k ~ 1/(Gamma_k - 1)^peso_pot, normalised; if
%      any Gamma_k <= 1 (inside the margin) that obstacle takes weight 1.
%      With a single obstacle the result is exactly M f.
%   3) Moving/rotating obstacles: the RELATIVE velocity f - x_dot_o is
%      modulated and x_dot_o is added back, with
%        x_dot_o = sum_k w_k exp(-(Gamma_k - 1)/sigma_k) (c_dot_k + w_k x (x - c_k))
%   4) Safety: if x is inside the boundary (Gamma < 1) a repulsive
%      velocity along the reference direction is added.
%   5) Smooth speed: the matrix M stretches the tangential component by
%      lambda_t = 1 + 1/Gamma (up to x2 on the boundary), which speeds the
%      end effector up right while skirting the obstacle. With
%      'limitar_rapidez' (default) the DIRECTION of M f is kept but its
%      magnitude does not exceed |f|: |x_dot_k| <= |f - x_dot_o|. Only the
%      speed changes, not the path, and impenetrability is preserved (the
%      normal component is only reduced).
%   6) Saturation |x_dot| <= v_max keeping the direction.
%
%   No tail effect (obstacle option 'cola' set to false): when the motion
%   is already moving away from the obstacle (coefficient of f along the
%   reference direction >= 0) that component is not compressed.
%
%   Inputs
%     x          : 3x1 position
%     t          : time [s]
%     f          : handle of the nominal DS, f(x) -> 3x1
%     obstaculos : array of structs (crear_obstaculo); empty = no obstacles
%     v_max      : (optional) velocity saturation [m/s]
%     opciones   : (optional) struct with
%                    .metodo    'CEM' (default) | 'OEM'
%                    .peso_pot  exponent of the weights (default 2)
%                    .v_rep     repulsive velocity inside the margin [m/s]
%                    .limitar_rapidez  true (default): |M f| <= |f|
%
%   info.f (nominal velocity), info.Gamma, info.pesos, info.M (if K = 1)

if nargin < 5 || isempty(v_max), v_max = inf; end
if nargin < 6, opciones = struct(); end
metodo   = opcion(opciones, 'metodo', 'CEM');
peso_pot = opcion(opciones, 'peso_pot', 2);
v_rep    = opcion(opciones, 'v_rep', 0.2);
lim_rap  = opcion(opciones, 'limitar_rapidez', true);

f_x = f(x);
K = numel(obstaculos);
info.f = f_x;
info.Gamma = zeros(1,K);
info.pesos = zeros(1,K);
info.M = eye(3);

if K == 0
    x_dot = saturar(f_x, v_max);
    return
end

%% Geometry of each obstacle and its velocity at x
Gam = zeros(1,K); nrm = zeros(3,K); ref = zeros(3,K); vo = zeros(3,K);
for k = 1:K
    [Gam(k), nrm(:,k), ~, ref(:,k)] = gamma_obstaculo(x, obstaculos(k), t, true);
    [c, c_dot, ~, w] = estado_obstaculo(obstaculos(k), t);
    vo(:,k) = c_dot + cross(w, x - c);
end
info.Gamma = Gam;

%% Weights (compute_weights from exercise 2, 'inverseGamma')
pesos = calcular_pesos(Gam, peso_pot);
info.pesos = pesos;

%% Equivalent obstacle velocity and relative velocity
xo_dot = zeros(3,1);
for k = 1:K
    e_k = exp(-(max(Gam(k), 1) - 1) / obstaculos(k).sigma);
    xo_dot = xo_dot + pesos(k) * e_k * vo(:,k);
end
f_rel = f_x - xo_dot;

%% Velocity modulated by each obstacle
V = zeros(3,K);
for k = 1:K
    [M, E] = matriz_modulacion(nrm(:,k), ref(:,k), Gam(k), obstaculos(k), metodo, f_rel);
    V(:,k) = M * f_rel;
    if lim_rap                                      % no speed-up while skirting
        nv = norm(V(:,k));  nf = norm(f_rel);
        if nv > nf, V(:,k) = V(:,k) * (nf / nv); end
    end
    if Gam(k) < 1                                   % inside the margin
        V(:,k) = V(:,k) + v_rep * ((1/max(Gam(k), 0.2))^5 - 1) * E(:,1);
    end
    if K == 1, info.M = M; end
end

%% Combination (interpolation of magnitude and direction)
if K == 1
    v = V(:,1);
else
    v = interpolar_direcciones(V, pesos, f_rel);
end

x_dot = saturar(v + xo_dot, v_max);
end

%% =========================================================================
function [M, E] = matriz_modulacion(n, r, G, obs, metodo, f_rel)
% compute_modulation_matrix() from exercise 2, in 3D
[e1, e2] = base_tangente(n);               % orthonormal basis [n e1 e2]
switch upper(metodo)
    case 'OEM'
        E = [n e1 e2];                     % orthogonal: E^-1 = E'
    otherwise                              % 'CEM'
        if r' * n < 0.05                   % r almost tangent: E would lose rank
            r = n;
        end
        E = [r e1 e2];                     % not orthogonal, full rank
end
delta = 1 / max(G, 1)^(1/obs.rho);         % Gamma <= 1 -> delta = 1
lam_r = 1 - delta;
lam_t = 1 + delta;
if ~obs.cola
    coef = E \ f_rel;                      % f expressed in the basis E
    if coef(1) >= 0                        % already moving away from the obstacle
        lam_r = 1;
    end
end
M = E * diag([lam_r lam_t lam_t]) / E;     % E D E^-1
end

function w = calcular_pesos(G, pot)
critico = G <= 1;
if any(critico)
    w = double(critico) / sum(critico);
else
    w = 1 ./ (G - 1).^pot;
    w = w / sum(w);
end
end

function v = interpolar_direcciones(V, pesos, f_rel)
% Interpolation in the space of directions ("kappa space"), 3D extension
% of the one in exercise 2 (which was only implemented in 2D there).
nf = norm(f_rel);
if nf < 1e-9
    v = V * pesos(:);
    return
end
fn = f_rel / nf;
[t1, t2] = base_tangente(fn);
T = [t1 t2];
K = size(V,2);
mag = sqrt(sum(V.^2, 1));
kap = zeros(2,K);
for k = 1:K
    if mag(k) < 1e-12, continue; end
    u  = V(:,k) / mag(k);
    cth = min(max(u' * fn, -1), 1);
    kp = T' * u;
    if norm(kp) > 1e-12
        kap(:,k) = acos(cth) * kp / norm(kp);
    end
end
m  = mag * pesos(:);
kk = kap * pesos(:);
nk = norm(kk);
if nk > 1e-12
    d = cos(nk) * fn + sin(nk) / nk * (T * kk);
else
    d = fn;
end
v = m * d;
end

function [e1, e2] = base_tangente(n)
% Two unit vectors orthogonal to n (and to each other)
[~, i] = min(abs(n));
a = zeros(3,1); a(i) = 1;
e1 = cross(n, a); e1 = e1 / norm(e1);
e2 = cross(n, e1);
end

function v = saturar(v, v_max)
nv = norm(v);
if nv > v_max
    v = v * (v_max / nv);
end
end

function val = opcion(s, campo, defecto)
if isfield(s, campo) && ~isempty(s.(campo)), val = s.(campo); else, val = defecto; end
end
