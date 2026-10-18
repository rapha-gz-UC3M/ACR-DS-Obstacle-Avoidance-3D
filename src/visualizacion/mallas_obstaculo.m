function mallas = mallas_obstaculo(obs, marg)
%MALLAS_OBSTACULO Superficie del obstaculo como rejillas {X,Y,Z} en coordenadas
%   LOCALES (relativas al centro c(t) del obstaculo). La usa exportar_glb.
%
%   mallas = mallas_obstaculo(obs, marg)    marg: 0 (real) u obs.margen

mallas = {};
switch obs.tipo
    case 'superelipsoide'
        mallas{end+1} = superelipsoide([0;0;0], obs.a + marg, obs.p, obs.R);
    case 'compuesto'
        for i = 1:numel(obs.partes)
            pa = obs.partes(i);
            mallas{end+1} = superelipsoide(obs.R*pa.c0, pa.a + marg, pa.p, obs.R*pa.R); %#ok<AGROW>
        end
    case 'capsula'
        P1 = obs.R * obs.extremos(:,1);
        P2 = obs.R * obs.extremos(:,2);
        r  = obs.radio + marg;
        s = P2 - P1;  L = norm(s);
        if L < eps, ez = [0;0;1]; else, ez = s / L; end
        [~, i] = min(abs(ez)); v = zeros(3,1); v(i) = 1;
        ex = cross(ez, v); ex = ex / norm(ex);  ey = cross(ez, ex);
        Rc = [ex ey ez];
        [th, zz] = meshgrid(linspace(0, 2*pi, 32), [0 L]);
        mallas{end+1} = rejilla(Rc * [r*cos(th(:))'; r*sin(th(:))'; zz(:)'] + repmat(P1, 1, numel(th)), size(th));
        [xs, ys, zs] = sphere(20);
        for k = 1:2
            if k == 1, Pk = P1; sg = -1; else, Pk = P2; sg = 1; end
            zh = zs; zh(sg*zh < 0) = 0;
            mallas{end+1} = rejilla(Rc * (r*[xs(:)'; ys(:)'; zh(:)']) + repmat(Pk, 1, numel(xs)), size(xs)); %#ok<AGROW>
        end
end
end

function m = superelipsoide(c, a, p, R)
[u, v] = meshgrid(linspace(-pi/2, pi/2, 24), linspace(-pi, pi, 33));
e = 1 ./ p;
sp = @(x, ex) sign(x) .* abs(x).^ex;
X = a(1) * sp(cos(u), e(1)) .* sp(cos(v), e(1));
Y = a(2) * sp(cos(u), e(2)) .* sp(sin(v), e(2));
Z = a(3) * sp(sin(u), e(3));
m = rejilla(R * [X(:)'; Y(:)'; Z(:)'] + repmat(c, 1, numel(X)), size(X));
end

function m = rejilla(P, sz)
m = {reshape(P(1,:), sz), reshape(P(2,:), sz), reshape(P(3,:), sz)};
end
