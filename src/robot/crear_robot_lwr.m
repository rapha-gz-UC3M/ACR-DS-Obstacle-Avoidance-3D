function [robot, lim] = crear_robot_lwr(masa_herramienta)
%CREAR_ROBOT_LWR Brazo de 7 GDL tipo KUKA LWR 4+ con dinamica (Robotics Toolbox 9.10).
%
%   robot = crear_robot_lwr(masa_herramienta)
%
%   Se usa este robot porque las demostraciones 3D de ds-opt (via-point,
%   sink, C-shape...) se grabaron por ensenanza kinestesica con un KUKA LWR
%   en el LASA (EPFL): estan expresadas en el sistema de su base, asi que
%   el espacio de trabajo coincide sin reescalar nada.
%
%   Cinematica: parametros D-H estandar del LWR 4+ (a_i = 0):
%       i   theta   d [m]    a    alpha
%       1   q1      0.3105   0    +pi/2
%       2   q2      0        0    -pi/2
%       3   q3      0.4      0    -pi/2
%       4   q4      0        0    +pi/2
%       5   q5      0.39     0    +pi/2
%       6   q6      0        0    -pi/2
%       7   q7      0.078    0     0
%
%   Dinamica: masas aproximadas del LWR 4+ y cada eslabon modelado como un
%   cilindro (r = 6 cm) para el tensor de inercia. NO son los parametros
%   identificados del robot real, pero dan un modelo dinamico coherente
%   (M(q), C(q,qd), g(q)) para validar el controlador. Se incluye la
%   inercia reflejada de los motores (G^2 Jm) y friccion viscosa.
%
%   La base se monta sobre un pedestal (ver BASE_XYZ abajo).
%
%   masa_herramienta : masa de la pinza/herramienta en la brida [kg] (def. 0.5)
%
%   lim : limites reales del KUKA LWR 4+ (hoja tecnica; comprobar con la
%         documentacion oficial de KUKA si se dispone de ella)
%         lim.q_max   [rad]    +-170, +-120, +-170, +-120, +-170, +-120, +-170 deg
%         lim.qd_max  [rad/s]   110, 110, 128, 128, 204, 184, 184 deg/s
%         lim.tau_max [N m]     176, 176, 100, 100, 100,  38,  38

if nargin < 1, masa_herramienta = 0.5; end
BASE_XYZ = [-0.10 0 0.20];   % posicion de la base en el sistema de los datos [m]

d     = [0.3105 0 0.4 0 0.39 0 0.078];
alpha = [pi/2 -pi/2 -pi/2 pi/2 pi/2 -pi/2 0];
masas = [2.7 2.7 2.5 2.4 1.7 1.6 0.3];
masas(7) = masas(7) + masa_herramienta;

% Centro de masas de cada eslabon en SU sistema D-H y eje del cilindro
%   (deducidos de la geometria: el brazo superior va de q2 a q4 a lo largo
%    de z2 / -y3, el antebrazo de q4 a q6 a lo largo de z4 / y5)
r_cdm = [ 0  -0.12  0  ;    % eslabon 1 (columna base, bajo el hombro)
          0   0     0.12;   % eslabon 2 (primera mitad del brazo)
          0   0.12  0  ;    % eslabon 3 (segunda mitad del brazo)
          0   0     0.12;   % eslabon 4 (primera mitad del antebrazo)
          0  -0.12  0  ;    % eslabon 5 (segunda mitad del antebrazo)
          0   0     0  ;    % eslabon 6 (muneca)
          0   0    -0.02];  % eslabon 7 (brida + herramienta)
eje_cil = [2 3 2 3 2 3 3];   % eje longitudinal del cilindro (1=x,2=y,3=z)
long    = [0.20 0.20 0.20 0.20 0.20 0.10 0.06];
radio   = 0.06;

G_red = 100;                                 % relacion de reduccion
Jm    = [3 3 3 3 1 1 1] * 1e-5;              % -> G^2 Jm = 0.3 / 0.1 kg m^2
B_art = 0.2;                                 % friccion viscosa articular [N m s/rad]

grados = pi/180;
qlim = [170 120 170 120 170 120 170]' * grados;

for i = 1:7
    L(i) = Link([0 d(i) 0 alpha(i)], 'standard'); %#ok<AGROW>
    L(i).m  = masas(i);
    L(i).r  = r_cdm(i,:);
    Iax = 0.5 * masas(i) * radio^2;
    Itr = masas(i) * (3*radio^2 + long(i)^2) / 12;
    Id  = [Itr Itr Itr];
    Id(eje_cil(i)) = Iax;
    L(i).I  = diag(Id);
    % Accionamiento (motor + reductora armonica, como el LWR real):
    % la inercia reflejada G^2*Jm se suma a la diagonal de M(q). Ademas de
    % ser realista, evita que la muneca sea tan ligera que la integracion
    % numerica se vuelva inestable con amortiguamientos altos.
    L(i).G  = G_red;
    L(i).Jm = Jm(i);              % inercia del rotor [kg m^2]
    L(i).B  = B_art / G_red^2;    % friccion viscosa del motor (G^2 B = B_art)
    L(i).Tc = [0 0];              % sin friccion de Coulomb
    L(i).qlim = [-qlim(i) qlim(i)];
end

robot = SerialLink(L, 'name', 'LWR 7GDL', 'comment', 'modelo aproximado KUKA LWR 4+');
robot.gravity = [0 0 9.81];
% Montaje: base sobre un pedestal de 20 cm, adelantada 10 cm hacia la zona
% de trabajo y girada 180 grados en z para que el robot "mire" hacia x < 0.
%  - q1 se mueve en torno a 0 (no cruza el limite de +-170 grados).
%  - El brazo trabaja doblado (no estirado al limite de alcance), con el
%    codo alto y el antebrazo bajando casi vertical hacia la pinza: asi el
%    cuerpo del brazo queda por encima de los objetos de la mesa.
robot.base = transl(BASE_XYZ(1), BASE_XYZ(2), BASE_XYZ(3)) * trotz(pi);
% Pinza de 10 cm: el punto controlado (x) es la punta de la herramienta.
robot.tool = transl(0, 0, 0.10);
lim.q_max   = qlim;
lim.qd_max  = [110 110 128 128 204 184 184]' * grados;
lim.tau_max = [176 176 100 100 100 38 38]';

robot.plotopt = {'noshadow', 'nowrist', 'noname', 'jointdiam', 1.2, ...
                 'linkcolor', [1 0.55 0.1], 'jointcolor', 0.75*[1 1 1], ...
                 'noshading', 'notiles', 'nojaxes'};
end
