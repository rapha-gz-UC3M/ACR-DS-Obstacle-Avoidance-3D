function [x_dot, info] = ds_modulado(x, t, f, obstaculos, v_max)
%DS_MODULADO Evitacion de obstaculos por modulacion del DS (Khansari & Billard 2012).
%
%   [x_dot, info] = ds_modulado(x, t, f, obstaculos, v_max)
%
%   Sistema modulado (con obstaculos moviles):
%       x_dot = M(x) * ( f(x) - xo_dot ) + xo_dot
%       M(x)  = prod_k  E_k D_k E_k^-1
%       E_k   = [ n_k  e1_k  e2_k ]      (normal + base del plano tangente)
%       D_k   = diag( 1 - w_k/|Gamma_k|^(1/rho),   1 + w_k/|Gamma_k|^(1/rho) (x2) )
%
%   - El autovalor normal (< 1) frena la componente que apunta al obstaculo
%     y vale 0 en la frontera -> la frontera es impenetrable.
%   - Los autovalores tangentes (> 1) aceleran el rodeo.
%   - Lejos (Gamma -> inf) M -> I y se recupera el DS aprendido, de modo que
%     se conserva la convergencia al atractor (salvo puntos de silla de medida
%     nula justo "detras" del obstaculo).
%   - w_k pondera varios obstaculos:
%       w_k = prod_{i~=k} (Gamma_i - 1) / ((Gamma_k - 1) + (Gamma_i - 1))
%
%   Entradas
%     x          : 3x1 posicion
%     t          : instante [s] (obstaculos moviles)
%     f          : handle del DS nominal, f(x) -> 3x1
%     obstaculos : array de structs (crear_obstaculo); vacio = sin obstaculos
%     v_max      : (opcional) saturacion de la velocidad [m/s]
%
%   info.Gamma, info.M, info.f (velocidad nominal)

if nargin < 5, v_max = inf; end
f_x = f(x);
K = numel(obstaculos);
info.f = f_x;
info.Gamma = zeros(1,K);
info.M = eye(3);

if K == 0
    x_dot = saturar(f_x, v_max);
    return
end

% Gamma, normal y velocidad de cada obstaculo
Gam = zeros(1,K); nrm = zeros(3,K); vo = zeros(3,K);
for k = 1:K
    [Gam(k), nrm(:,k)] = gamma_obstaculo(x, obstaculos(k), t, true);
    [~, vo(:,k)] = estado_obstaculo(obstaculos(k), t);
end
info.Gamma = Gam;
Gc = max(Gam, 1 + 1e-6);          % dentro de la frontera -> se satura

% Pesos entre obstaculos
w = ones(1,K);
if K > 1
    for k = 1:K
        for i = [1:k-1, k+1:K]
            w(k) = w(k) * (Gc(i)-1) / ((Gc(k)-1) + (Gc(i)-1));
        end
    end
end

% Velocidad del obstaculo "equivalente" (media ponderada)
xo_dot = vo * w(:);
f_rel  = f_x - xo_dot;

M = eye(3);
for k = 1:K
    n  = nrm(:,k);
    [e1, e2] = base_tangente(n);
    E  = [n e1 e2];                     % ortonormal -> E^-1 = E'
    s  = w(k) / Gc(k)^(1/obstaculos(k).rho);
    lam_n = 1 - s;
    lam_t = 1 + s;
    % Sin efecto cola: si ya nos alejamos del obstaculo no se frena
    if ~obstaculos(k).cola && (n' * f_rel) >= 0
        lam_n = 1;
    end
    M = M * (E * diag([lam_n lam_t lam_t]) * E');
end
info.M = M;

x_dot = saturar(M * f_rel + xo_dot, v_max);
end

function [e1, e2] = base_tangente(n)
% Dos vectores unitarios ortogonales a n (y entre si)
[~, i] = min(abs(n));
v = zeros(3,1); v(i) = 1;
e1 = cross(n, v); e1 = e1 / norm(e1);
e2 = cross(n, e1);
end

function v = saturar(v, v_max)
nv = norm(v);
if nv > v_max
    v = v * (v_max / nv);
end
end
