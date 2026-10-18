function dirs = setup_paths()
%SETUP_PATHS Anade al path de MATLAB el codigo del proyecto y sus dependencias.
%
%   dirs = setup_paths()
%
%   - src/                                 codigo de este proyecto
%   - third_party/exercise1_learning/      paquete de la practica (ds-opt,
%                                          phys-gmm, YALMIP, PENLAB, SeDuMi,
%                                          Robotics Toolbox 9.10)
%
%   Devuelve las carpetas que usa main.m:
%     dirs.raiz        raiz del repositorio
%     dirs.ds_opt      third_party/exercise1_learning/ds-opt (datasets y modelos)
%     dirs.resultados  carpeta donde se guardan figuras, videos y .glb

raiz = fileparts(mfilename('fullpath'));
practica = fullfile(raiz, 'third_party', 'exercise1_learning');

if ~exist(practica, 'dir')
    error(['No se encuentra %s.\nEl repositorio debe incluir el paquete de la ' ...
           'practica en third_party/ (ver README.md).'], practica);
end

addpath(raiz);
addpath(genpath(fullfile(raiz, 'src')));
addpath(genpath(practica));

% rvctools trae una version de SerialLink para Octave que choca con la de
% MATLAB: se quita del path
oct_dir = fullfile(practica, 'simple-robot-tools', 'robot-9.10', 'rvctools', 'robot', 'Octave');
if exist(oct_dir, 'dir')
    warning('off', 'MATLAB:rmpath:DirNotFound');
    rmpath(genpath(oct_dir));
end

dirs.raiz       = raiz;
dirs.ds_opt     = fullfile(practica, 'ds-opt');
dirs.resultados = fullfile(raiz, 'resultados');
if ~exist(dirs.resultados, 'dir'), mkdir(dirs.resultados); end
end
