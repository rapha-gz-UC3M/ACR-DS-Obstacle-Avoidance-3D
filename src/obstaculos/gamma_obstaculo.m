function [Gamma, n, dist] = gamma_obstaculo(x, obs, t, usar_margen)
%GAMMA_OBSTACULO Funcion de distancia Gamma(x), normal n(x) y distancia a la superficie.
%
%   [Gamma, n, dist] = gamma_obstaculo(x, obs, t, usar_margen)
%
%   x            : 3xN puntos
%   obs          : obstaculo (crear_obstaculo)
%   t            : instante (para obstaculos moviles)
%   usar_margen  : true  -> frontera de seguridad (obstaculo + margen)
%                  false -> superficie real del obstaculo
%
%   Gamma : 1xN  (Gamma >= 1 fuera del obstaculo)
%   n     : 3xN  normal unitaria exterior, n = grad(Gamma)/|grad(Gamma)|
%   dist  : 1xN  distancia a la superficie [m] (< 0 = dentro). Exacta para
%           esferas y capsulas; aproximacion radial para superelipsoides.

if nargin < 4, usar_margen = true; end
c = estado_obstaculo(obs, t);
N = size(x,2);
marg = obs.margen * usar_margen;

switch obs.tipo
    case 'superelipsoide'
        [Gamma, n, dist] = gamma_superelipsoide(x, c, obs.a + marg, obs.p, obs.R);

    case 'capsula'
        P1 = c + obs.R * obs.extremos(:,1);
        P2 = c + obs.R * obs.extremos(:,2);
        r  = obs.radio + marg;
        s  = P2 - P1;
        lam = (s' * (x - repmat(P1,1,N))) / max(s'*s, eps);   % proyeccion
        lam = min(max(lam, 0), 1);
        Pc  = repmat(P1,1,N) + s * lam;                       % punto mas cercano
        v   = x - Pc;
        d   = sqrt(sum(v.^2, 1));
        Gamma = (d / r).^2;
        dd = d; dd(dd < eps) = 1;
        n   = v ./ repmat(dd, 3, 1);
        dist = d - r;

    case 'compuesto'
        Gamma = inf(1,N); n = zeros(3,N); dist = inf(1,N);
        for i = 1:numel(obs.partes)
            pa = obs.partes(i);
            ci = c + obs.R * pa.c0;
            [Gi, ni, di] = gamma_superelipsoide(x, ci, pa.a + marg, pa.p, obs.R * pa.R);
            mejor = Gi < Gamma;               % union -> la parte mas cercana manda
            Gamma(mejor) = Gi(mejor);
            n(:,mejor)   = ni(:,mejor);
            dist = min(dist, di);
        end

    otherwise
        error('Tipo de obstaculo desconocido: %s', obs.tipo);
end
end

%% -------------------------------------------------------------------------
function [Gamma, n, dist] = gamma_superelipsoide(x, c, a, p, R)
% Gamma(xt) = sum_i |xt_i/a_i|^(2 p_i),  xt = R'(x - c)
N  = size(x,2);
xt = R' * (x - repmat(c,1,N));
pp = repmat(p(:), 1, N);
aa = repmat(a(:), 1, N);
u  = xt ./ aa;
Gamma = sum(abs(u).^(2*pp), 1);

% gradiente: dGamma/dxt_i = 2 p_i / a_i * sign(u_i) |u_i|^(2p_i - 1)
g = 2*pp ./ aa .* sign(u) .* abs(u).^(2*pp - 1);
n = R * g;
nn = sqrt(sum(n.^2,1));
nn(nn < eps) = 1;
n = n ./ repmat(nn, 3, 1);

% Distancia radial: s tal que Gamma(s*xt) = 1 (biseccion); dist = (1-s)|xt|
r  = sqrt(sum(xt.^2,1));
lo = zeros(1,N);  hi = ones(1,N);
gam = @(s) sum(abs(repmat(s,3,1).*u).^(2*pp), 1);
for it = 1:60                                    % acotar el intervalo
    dentro = gam(hi) < 1;
    if ~any(dentro), break; end
    hi(dentro) = 2*hi(dentro);
end
for it = 1:40
    mid = (lo + hi)/2;
    fuera = gam(mid) > 1;
    hi(fuera) = mid(fuera);
    lo(~fuera) = mid(~fuera);
end
dist = (1 - (lo + hi)/2) .* r;
dist(r < 1e-9) = -min(a);                        % punto en el centro
end
