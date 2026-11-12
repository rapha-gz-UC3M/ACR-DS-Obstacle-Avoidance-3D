function obs = crear_obstaculo(centro, semiejes, varargin)
%CREAR_OBSTACULO Defines a 3D obstacle for the DS modulation.
%
%   obs = crear_obstaculo(centro, semiejes, 'Name', value, ...)
%
%   Equivalent to the Obstacle class of exercise 2 (obstacle.py: x0, a, p,
%   th_r, sf, xd, w, sigma, tail_effect), extended to 3D and more shapes.
%
%   Types ('tipo'):
%   - 'superelipsoide' (default): sphere, ellipsoid or rounded "box"
%         Gamma(xt) = sum_i | xt_i / a_i |^(2 p_i),   xt = R(t)'(x - c(t))
%         p = 1 -> ellipsoid/sphere;  p = 2..4 -> rounded cuboid
%   - 'capsula': segment [P1, P2] thickened by a radius r
%         Gamma(x) = ( dist(x, segment) / r )^2
%   - 'compuesto': union of several superellipsoids (CONCAVE shapes, e.g.
%         L or U, as long as they are star-shaped with respect to the
%         reference point)                 Gamma(x) = min_i Gamma_i(x)
%
%   In all cases:  Gamma < 1 inside, = 1 on the surface, > 1 outside.
%
%   Inputs
%     centro   : 3x1, obstacle centre at t = 0 [m]
%     semiejes : 3x1, semi-axes a_i ('superelipsoide' only; [] otherwise)
%
%   Options
%     'tipo'        'superelipsoide' | 'capsula' | 'compuesto'
%     'potencia'    p_i (scalar or 3x1) of the superellipsoid
%     'R'           initial 3x3 orientation of the obstacle (default I)
%     'referencia'  reference point RELATIVE to the centre, in the obstacle
%                   frame (default [0;0;0] = the centre). It is the point
%                   from which the reference direction of the CEM matrix
%                   starts; it must lie inside the obstacle and the
%                   obstacle must be star-shaped with respect to it
%     'extremos'    3x2, capsule end points RELATIVE to the centre
%     'radio'       capsule radius [m]
%     'partes'      array of superellipsoid obstacles forming the
%                   composite (their centres are RELATIVE to the centre)
%     'margen'      safety margin [m] (gripper radius). Default 0.05
%     'rho'         reactivity (rho > 1 reacts from farther away). Default 1
%     'cola'        true = keeps the tail effect (tail_effect). Default false
%     'vel'         constant linear velocity of the centre [m/s] (3x1)
%     'mov'         handle @(t) -> [c(t), c_dot(t)] (3x2): arbitrary
%                   trajectory x_obs(t); takes priority over 'vel'
%     'w'           constant angular velocity [rad/s] (3x1, world
%                   axes): the obstacle spins about its centre
%     'sigma'       weight of the obstacle velocity in the modulation,
%                   exp(-(Gamma-1)/sigma) (as in exercise 2). Default 1
%     'nombre'      label for legends
%     'color'       RGB colour used to draw it

p = inputParser;
addParameter(p, 'tipo', 'superelipsoide');
addParameter(p, 'potencia', 1);
addParameter(p, 'R', eye(3));
addParameter(p, 'referencia', [0;0;0]);
addParameter(p, 'extremos', zeros(3,2));
addParameter(p, 'radio', 0);
addParameter(p, 'partes', []);
addParameter(p, 'margen', 0.05);
addParameter(p, 'rho', 1);
addParameter(p, 'cola', false);
addParameter(p, 'vel', [0;0;0]);
addParameter(p, 'mov', []);
addParameter(p, 'w', [0;0;0]);
addParameter(p, 'sigma', 1);
addParameter(p, 'nombre', 'obstacle');
addParameter(p, 'color', [0.85 0.33 0.10]);
parse(p, varargin{:});
o = p.Results;

if isempty(semiejes), semiejes = [0;0;0]; end

obs = struct();
obs.tipo     = o.tipo;
obs.c0       = centro(:);
obs.a        = semiejes(:);
obs.p        = o.potencia(:) .* ones(3,1);
obs.R        = o.R;
obs.ref      = o.referencia(:);
obs.extremos = o.extremos;
obs.radio    = o.radio;
obs.partes   = o.partes;
obs.margen   = o.margen;
obs.a_seg    = obs.a + o.margen;   % semi-axes of the safety boundary
obs.rho      = o.rho;
obs.cola     = o.cola;
obs.vel      = o.vel(:);
obs.mov      = o.mov;
obs.w        = o.w(:);
obs.sigma    = o.sigma;
obs.nombre   = o.nombre;
obs.color    = o.color;
end
