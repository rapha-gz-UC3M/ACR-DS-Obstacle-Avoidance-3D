function h = dibujar_obstaculo(obs, t, alpha_cara, dibujar_margen)
%DIBUJAR_OBSTACULO Dibuja el obstaculo (y opcionalmente su margen de seguridad).
%
%   h = dibujar_obstaculo(obs, t, alpha_cara, dibujar_margen)
%
%   Superelipsoide: parametrizacion de la superficie Gamma = 1
%     xt = a .* [ s(cos u,1/p) s(cos v,1/p);  s(cos u,1/p) s(sin v,1/p);  s(sin u,1/p) ]
%     con s(c, e) = sign(c)|c|^e   ->   sum |xt_i/a_i|^(2p) = 1
%   Capsula: cilindro entre los extremos + dos semiesferas.
%   Compuesto: se dibuja cada parte.

if nargin < 3, alpha_cara = 0.85; end
if nargin < 4, dibujar_margen = true; end

[c, ~, R] = estado_obstaculo(obs, t);
obs.R = R;                        % orientacion en el instante t
h = dibujar_forma(obs, c, 0, obs.color, alpha_cara);
if dibujar_margen && obs.margen > 0
    h = [h, dibujar_forma(obs, c, obs.margen, obs.color, 0.12)];
end
end

%% -------------------------------------------------------------------------
function h = dibujar_forma(obs, c, marg, color, alpha_cara)
h = [];
switch obs.tipo
    case 'superelipsoide'
        h = superelipsoide(c, obs.a + marg, obs.p, obs.R, color, alpha_cara);
    case 'compuesto'
        for i = 1:numel(obs.partes)
            pa = obs.partes(i);
            h = [h, superelipsoide(c + obs.R*pa.c0, pa.a + marg, pa.p, obs.R*pa.R, color, alpha_cara)]; %#ok<AGROW>
            hold on
        end
    case 'capsula'
        P1 = c + obs.R * obs.extremos(:,1);
        P2 = c + obs.R * obs.extremos(:,2);
        r  = obs.radio + marg;
        h = capsula(P1, P2, r, color, alpha_cara);
end
end

function h = superelipsoide(c, a, p, R, color, alpha_cara)
nu = 30; nv = 40;
[u, v] = meshgrid(linspace(-pi/2, pi/2, nu), linspace(-pi, pi, nv));
e = 1 ./ p;
sp = @(x, ex) sign(x) .* abs(x).^ex;
X = a(1) * sp(cos(u), e(1)) .* sp(cos(v), e(1));
Y = a(2) * sp(cos(u), e(2)) .* sp(sin(v), e(2));
Z = a(3) * sp(sin(u), e(3));
h = malla(R * [X(:)'; Y(:)'; Z(:)'] + repmat(c, 1, numel(X)), size(X), color, alpha_cara);
end

function h = capsula(P1, P2, r, color, alpha_cara)
s = P2 - P1;  L = norm(s);
if L < eps, ez = [0;0;1]; else, ez = s / L; end
[~, i] = min(abs(ez)); v = zeros(3,1); v(i) = 1;
ex = cross(ez, v); ex = ex / norm(ex);  ey = cross(ez, ex);
Rc = [ex ey ez];
% cuerpo cilindrico
[th, zz] = meshgrid(linspace(0, 2*pi, 40), [0 L]);
P = Rc * [r*cos(th(:))'; r*sin(th(:))'; zz(:)'] + repmat(P1, 1, numel(th));
h = malla(P, size(th), color, alpha_cara);
hold on
% semiesferas
[xs, ys, zs] = sphere(24);
for k = 1:2
    if k == 1, Pk = P1; sg = -1; else, Pk = P2; sg = 1; end
    zh = zs; zh(sg*zh < 0) = 0;                % media esfera
    P = Rc * (r * [xs(:)'; ys(:)'; zh(:)']) + repmat(Pk, 1, numel(xs));
    h = [h, malla(P, size(xs), color, alpha_cara)]; %#ok<AGROW>
end
end

function h = malla(P, sz, color, alpha_cara)
h = surf(reshape(P(1,:), sz), reshape(P(2,:), sz), reshape(P(3,:), sz), ...
         'FaceColor', color, 'EdgeColor', 'none', 'FaceAlpha', alpha_cara);
end
