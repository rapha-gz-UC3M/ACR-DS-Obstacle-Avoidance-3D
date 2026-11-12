function [robot, lim] = crear_robot_lwr(masa_herramienta)
%CREAR_ROBOT_LWR 7-DOF KUKA LWR 4+ type arm with dynamics (Robotics Toolbox 9.10).
%
%   robot = crear_robot_lwr(masa_herramienta)
%
%   This robot is used because the 3D demonstrations of ds-opt (via-point,
%   sink, C-shape...) were recorded by kinesthetic teaching with a KUKA LWR
%   at LASA (EPFL): they are expressed in its base frame, so the workspace
%   matches without rescaling anything.
%
%   Kinematics: standard D-H parameters of the LWR 4+ (a_i = 0):
%       i   theta   d [m]    a    alpha
%       1   q1      0.3105   0    +pi/2
%       2   q2      0        0    -pi/2
%       3   q3      0.4      0    -pi/2
%       4   q4      0        0    +pi/2
%       5   q5      0.39     0    +pi/2
%       6   q6      0        0    -pi/2
%       7   q7      0.078    0     0
%
%   Dynamics: approximate masses of the LWR 4+, each link modelled as a
%   cylinder (r = 6 cm) for the inertia tensor. These are NOT the identified
%   parameters of the real robot, but they give a consistent dynamic model
%   (M(q), C(q,qd), g(q)) to validate the controller. The reflected motor
%   inertia (G^2 Jm) and viscous friction are included.
%
%   The base is mounted on a pedestal (see BASE_XYZ below).
%
%   masa_herramienta : mass of the gripper/tool at the flange [kg] (default 0.5)
%
%   lim : real limits of the KUKA LWR 4+ (datasheet; check against the
%         official KUKA documentation if available)
%         lim.q_max   [rad]    +-170, +-120, +-170, +-120, +-170, +-120, +-170 deg
%         lim.qd_max  [rad/s]   110, 110, 128, 128, 204, 184, 184 deg/s
%         lim.tau_max [N m]     176, 176, 100, 100, 100,  38,  38

if nargin < 1, masa_herramienta = 0.5; end
BASE_XYZ = [-0.10 0 0.20];   % base position in the frame of the data [m]

d     = [0.3105 0 0.4 0 0.39 0 0.078];
alpha = [pi/2 -pi/2 -pi/2 pi/2 pi/2 -pi/2 0];
masas = [2.7 2.7 2.5 2.4 1.7 1.6 0.3];
masas(7) = masas(7) + masa_herramienta;

% Centre of mass of each link in ITS D-H frame and cylinder axis
%   (derived from the geometry: the upper arm goes from q2 to q4 along
%    z2 / -y3, the forearm from q4 to q6 along z4 / y5)
r_cdm = [ 0  -0.12  0  ;    % link 1 (base column, below the shoulder)
          0   0     0.12;   % link 2 (first half of the upper arm)
          0   0.12  0  ;    % link 3 (second half of the upper arm)
          0   0     0.12;   % link 4 (first half of the forearm)
          0  -0.12  0  ;    % link 5 (second half of the forearm)
          0   0     0  ;    % link 6 (wrist)
          0   0    -0.02];  % link 7 (flange + tool)
eje_cil = [2 3 2 3 2 3 3];   % longitudinal axis of the cylinder (1=x,2=y,3=z)
long    = [0.20 0.20 0.20 0.20 0.20 0.10 0.06];
radio   = 0.06;

G_red = 100;                                 % gear ratio
Jm    = [3 3 3 3 1 1 1] * 1e-5;              % -> G^2 Jm = 0.3 / 0.1 kg m^2
B_art = 0.2;                                 % joint viscous friction [N m s/rad]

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
    % Drive (motor + harmonic gearbox, like the real LWR): the reflected
    % inertia G^2*Jm is added to the diagonal of M(q). Besides being
    % realistic, it prevents the wrist from being so light that the
    % numerical integration becomes unstable with high damping.
    L(i).G  = G_red;
    L(i).Jm = Jm(i);              % rotor inertia [kg m^2]
    L(i).B  = B_art / G_red^2;    % motor viscous friction (G^2 B = B_art)
    L(i).Tc = [0 0];              % no Coulomb friction
    L(i).qlim = [-qlim(i) qlim(i)];
end

robot = SerialLink(L, 'name', 'LWR 7DOF', 'comment', 'approximate KUKA LWR 4+ model');
robot.gravity = [0 0 9.81];
% Mounting: base on a 20 cm pedestal, moved 10 cm towards the work area
% and rotated 180 degrees about z so that the robot "faces" x < 0.
%  - q1 moves around 0 (it does not cross the +-170 degree limit).
%  - The arm works bent (not stretched to the reach limit), with the
%    elbow high and the forearm coming down almost vertically to the
%    gripper: the arm body stays above the objects on the table.
robot.base = transl(BASE_XYZ(1), BASE_XYZ(2), BASE_XYZ(3)) * trotz(pi);
% 10 cm gripper: the controlled point (x) is the tool tip.
robot.tool = transl(0, 0, 0.10);
lim.q_max   = qlim;
lim.qd_max  = [110 110 128 128 204 184 184]' * grados;
lim.tau_max = [176 176 100 100 100 38 38]';

robot.plotopt = {'noshadow', 'nowrist', 'noname', 'jointdiam', 1.2, ...
                 'linkcolor', [1 0.55 0.1], 'jointcolor', 0.75*[1 1 1], ...
                 'noshading', 'notiles', 'nojaxes'};
end
