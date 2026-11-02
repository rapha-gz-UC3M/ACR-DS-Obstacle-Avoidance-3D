function obs = crear_obstaculo(centro, semiejes, varargin)
%CREAR_OBSTACULO Define un obstaculo 3D para la modulacion del DS.
%
%   obs = crear_obstaculo(centro, semiejes, 'Nombre', valor, ...)
%
%   Equivale a la clase Obstacle del ejercicio 2 (obstacle.py: x0, a, p,
%   th_r, sf, xd, w, sigma, tail_effect), ampliada a 3D y a mas formas.
%
%   Tipos ('tipo'):
%   - 'superelipsoide' (por defecto): esfera, elipsoide o "caja" redondeada
%         Gamma(xt) = sum_i | xt_i / a_i |^(2 p_i),   xt = R(t)'(x - c(t))
%         p = 1 -> elipsoide/esfera;  p = 2..4 -> paralelepipedo redondeado
%   - 'capsula': segmento [P1, P2] engordado con un radio r
%         Gamma(x) = ( dist(x, segmento) / r )^2
%   - 'compuesto': union de varios superelipsoides (formas CONCAVAS, p.ej.
%         en L o en U, siempre que sean "star-shaped" respecto al punto de
%         referencia)                      Gamma(x) = min_i Gamma_i(x)
%
%   En todos los casos:  Gamma < 1 dentro, = 1 en la superficie, > 1 fuera.
%
%   Entradas
%     centro   : 3x1, centro del obstaculo en t = 0 [m]
%     semiejes : 3x1, semiejes a_i (solo 'superelipsoide'; [] en los demas)
%
%   Opciones
%     'tipo'        'superelipsoide' | 'capsula' | 'compuesto'
%     'potencia'    p_i (escalar o 3x1) del superelipsoide
%     'R'           orientacion 3x3 inicial del obstaculo (por defecto I)
%     'referencia'  punto de referencia RELATIVO al centro, en el sistema
%                   del obstaculo (por defecto [0;0;0] = el centro). Es el
%                   punto del que sale la direccion de referencia de la
%                   matriz CEM; debe estar dentro del obstaculo y el
%                   obstaculo debe ser "star-shaped" respecto a el
%     'extremos'    3x2, extremos de la capsula RELATIVOS al centro
%     'radio'       radio de la capsula [m]
%     'partes'      array de obstaculos superelipsoide que forman el
%                   compuesto (sus centros son RELATIVOS al centro)
%     'margen'      margen de seguridad [m] (radio de la pinza). Def. 0.05
%     'rho'         reactividad (rho > 1 reacciona desde mas lejos). Def. 1
%     'cola'        true = mantiene el "efecto cola" (tail_effect). Def. false
%     'vel'         velocidad lineal constante del centro [m/s] (3x1)
%     'mov'         handle @(t) -> [c(t), c_dot(t)] (3x2): trayectoria
%                   arbitraria x_obs(t); tiene prioridad sobre 'vel'
%     'w'           velocidad angular constante [rad/s] (3x1, ejes del
%                   mundo): el obstaculo gira sobre su centro
%     'sigma'       peso de la velocidad del obstaculo en la modulacion,
%                   exp(-(Gamma-1)/sigma) (como en el ejercicio 2). Def. 1
%     'nombre'      texto para leyendas
%     'color'       color RGB para dibujarlo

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
addParameter(p, 'nombre', 'obstaculo');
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
obs.a_seg    = obs.a + o.margen;   % semiejes de la frontera de seguridad
obs.rho      = o.rho;
obs.cola     = o.cola;
obs.vel      = o.vel(:);
obs.mov      = o.mov;
obs.w        = o.w(:);
obs.sigma    = o.sigma;
obs.nombre   = o.nombre;
obs.color    = o.color;
end
