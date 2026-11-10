function [x_dot, info] = ds_modulado(x, t, f, obstaculos, v_max, opciones)
%DS_MODULADO Evitacion de obstaculos 3D por modulacion del DS.
%
%   [x_dot, info] = ds_modulado(x, t, f, obstaculos, v_max, opciones)
%
%   Port a MATLAB y extension a 3D de obs_avoidance_interpolation_moving()
%   y compute_modulation_matrix() (linear_modulations.py, ejercicio 2,
%   L. Huber), basados en Khansari-Zadeh & Billard (2012) y Huber, Billard
%   & Slotine (2019):
%
%   1) Para cada obstaculo k:
%        - base ortonormal [n, e1, e2]  (n = grad Gamma / |grad Gamma|)
%        - E_k = [r, e1, e2]   (CEM, por defecto: r = direccion desde el
%                               punto de referencia; no ortogonal)
%          E_k = [n, e1, e2]   (OEM: matriz ortogonal original)
%        - D_k = diag(1 - 1/Gamma^(1/rho),  1 + 1/Gamma^(1/rho) (x2))
%        - M_k = E_k D_k E_k^-1,    x_dot_k = M_k (f - x_dot_o)
%   2) Varios obstaculos: interpolacion ponderada de las velocidades
%      modificadas, MAGNITUD y DIRECCION por separado (la direccion se
%      interpola en el "espacio kappa" tangente a la esfera unidad en torno
%      a f/|f|). Pesos  w_k ~ 1/(Gamma_k - 1)^peso_pot, normalizados; si
%      algun Gamma_k <= 1 (dentro del margen) ese obstaculo pesa 1.
%      Con un solo obstaculo el resultado es exactamente M f.
%   3) Obstaculos moviles/giratorios: se modula la velocidad RELATIVA
%      f - x_dot_o y se le vuelve a sumar x_dot_o, con
%        x_dot_o = sum_k w_k exp(-(Gamma_k - 1)/sigma_k) (c_dot_k + w_k x (x - c_k))
%   4) Seguridad: si x esta dentro de la frontera (Gamma < 1) se anade
%      una velocidad repulsiva a lo largo de la direccion de referencia.
%   5) Rapidez suave: la matriz M estira la componente tangencial con
%      lambda_t = 1 + 1/Gamma (hasta x2 en la frontera), lo que acelera el
%      efector justo al bordear el obstaculo. Con 'limitar_rapidez' (por
%      defecto) se conserva la DIRECCION de M f pero su modulo no supera
%      |f|: |x_dot_k| <= |f - x_dot_o|. Solo cambia la rapidez, no el
%      camino, y la propiedad de impenetrabilidad se mantiene (la componente
%      normal solo se reduce).
%   6) Saturacion |x_dot| <= v_max conservando la direccion.
%
%   Sin "efecto cola" (opcion 'cola' del obstaculo a false): cuando el
%   movimiento ya se aleja del obstaculo (coeficiente de f sobre la
%   direccion de referencia >= 0) no se comprime esa componente.
%
%   Entradas
%     x          : 3x1 posicion
%     t          : instante [s]
%     f          : handle del DS nominal, f(x) -> 3x1
%     obstaculos : array de structs (crear_obstaculo); vacio = sin obstaculos
%     v_max      : (opcional) saturacion de la velocidad [m/s]
%     opciones   : (opcional) struct con
%                    .metodo    'CEM' (por defecto) | 'OEM'
%                    .peso_pot  exponente de los pesos (por defecto 2)
%                    .v_rep     velocidad repulsiva dentro del margen [m/s]
%                    .limitar_rapidez  true (por defecto): |M f| <= |f|
%
%   info.f (velocidad nominal), info.Gamma, info.pesos, info.M (si K = 1)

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

%% Geometria de cada obstaculo y su velocidad en x
Gam = zeros(1,K); nrm = zeros(3,K); ref = zeros(3,K); vo = zeros(3,K);
for k = 1:K
    [Gam(k), nrm(:,k), ~, ref(:,k)] = gamma_obstaculo(x, obstaculos(k), t, true);
    [c, c_dot, ~, w] = estado_obstaculo(obstaculos(k), t);
    vo(:,k) = c_dot + cross(w, x - c);
end
info.Gamma = Gam;

%% Pesos (compute_weights del ejercicio 2, 'inverseGamma')
pesos = calcular_pesos(Gam, peso_pot);
info.pesos = pesos;

%% Velocidad del obstaculo equivalente y velocidad relativa
xo_dot = zeros(3,1);
for k = 1:K
    e_k = exp(-(max(Gam(k), 1) - 1) / obstaculos(k).sigma);
    xo_dot = xo_dot + pesos(k) * e_k * vo(:,k);
end
f_rel = f_x - xo_dot;

%% Velocidad modulada por cada obstaculo
V = zeros(3,K);
for k = 1:K
    [M, E] = matriz_modulacion(nrm(:,k), ref(:,k), Gam(k), obstaculos(k), metodo, f_rel);
    V(:,k) = M * f_rel;
    if lim_rap                                      % sin acelerones al bordear
        nv = norm(V(:,k));  nf = norm(f_rel);
        if nv > nf, V(:,k) = V(:,k) * (nf / nv); end
    end
    if Gam(k) < 1                                   % dentro del margen
        V(:,k) = V(:,k) + v_rep * ((1/max(Gam(k), 0.2))^5 - 1) * E(:,1);
    end
    if K == 1, info.M = M; end
end

%% Combinacion (interpolacion de magnitud y direccion)
if K == 1
    v = V(:,1);
else
    v = interpolar_direcciones(V, pesos, f_rel);
end

x_dot = saturar(v + xo_dot, v_max);
end

%% =========================================================================
function [M, E] = matriz_modulacion(n, r, G, obs, metodo, f_rel)
% compute_modulation_matrix() del ejercicio 2, en 3D
[e1, e2] = base_tangente(n);               % base ortonormal [n e1 e2]
switch upper(metodo)
    case 'OEM'
        E = [n e1 e2];                     % ortogonal: E^-1 = E'
    otherwise                              % 'CEM'
        if r' * n < 0.05                   % r casi tangente: E perderia rango
            r = n;
        end
        E = [r e1 e2];                     % no ortogonal, rango completo
end
delta = 1 / max(G, 1)^(1/obs.rho);         % Gamma <= 1 -> delta = 1
lam_r = 1 - delta;
lam_t = 1 + delta;
if ~obs.cola
    coef = E \ f_rel;                      % f expresado en la base E
    if coef(1) >= 0                        % ya se aleja del obstaculo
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
% Interpolacion en el espacio de direcciones ("kappa space"), extension a
% 3D de la del ejercicio 2 (alli solo estaba implementada en 2D).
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
% Dos vectores unitarios ortogonales a n (y entre si)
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
