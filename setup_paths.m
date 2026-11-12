function dirs = setup_paths()
%SETUP_PATHS Adds the project code and its dependencies to the MATLAB path.
%
%   dirs = setup_paths()
%
%   - src/                                 code of this project
%   - third_party/exercise1_learning/      lab package (ds-opt,
%                                          phys-gmm, YALMIP, PENLAB, SeDuMi,
%                                          Robotics Toolbox 9.10)
%
%   Returns the folders used by main.m:
%     dirs.raiz        repository root
%     dirs.ds_opt      third_party/exercise1_learning/ds-opt (datasets and models)
%     dirs.resultados  folder where figures, videos and .glb files are saved

raiz = fileparts(mfilename('fullpath'));
practica = fullfile(raiz, 'third_party', 'exercise1_learning');

if ~exist(practica, 'dir')
    error(['%s not found.\nThe repository must include the lab package ' ...
           'in third_party/ (see README.md).'], practica);
end

addpath(raiz);
addpath(genpath(fullfile(raiz, 'src')));
addpath(genpath(practica));

% rvctools ships an Octave version of SerialLink that clashes with the
% MATLAB one: it is removed from the path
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
