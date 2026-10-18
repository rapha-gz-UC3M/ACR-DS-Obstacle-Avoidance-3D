function [Data, Data_sh, att, x0_all, dt, data] = load_3D_demos(ds_opt_dir, dataset_file, traj_ids, sub_sample)
%LOAD_3D_DEMOS Carga demostraciones 3D de ds-opt/datasets de forma determinista.
%
%   [Data, Data_sh, att, x0_all, dt, data] = load_3D_demos(ds_opt_dir, file, traj_ids, sub_sample)
%
%   Es igual que load_dataset_DS (ds-opt) pero:
%     - permite elegir QUE trayectorias se usan (traj_ids) en lugar de
%       escogerlas al azar con randsample (que ademas necesita la
%       Statistics Toolbox),
%     - acepta cualquier fichero .mat del directorio datasets.
%
%   Entradas
%     ds_opt_dir   : ruta a la carpeta ds-opt
%     dataset_file : p.ej. '3D_viapoint_3.mat'
%     traj_ids     : indices de las demostraciones a usar (vacio = todas)
%     sub_sample   : submuestreo temporal (3-5 para datos reales a 100 Hz)
%
%   Salidas (mismo formato que ds-opt)
%     Data    : [x; x_dot] (6 x N) con todas las demostraciones concatenadas
%     Data_sh : idem pero desplazado para que el atractor este en el origen
%     att     : atractor (3x1) = media de los puntos finales
%     x0_all  : puntos iniciales de cada demostracion (3 x n_demos)
%     dt      : periodo de muestreo estimado

S = load(fullfile(ds_opt_dir, 'datasets', dataset_file));
raw = S.data;
if isempty(traj_ids)
    traj_ids = 1:numel(raw);
end
traj_ids = traj_ids(traj_ids <= numel(raw));

data = cell(1, numel(traj_ids));
for l = 1:numel(traj_ids)
    data{l} = raw{traj_ids(l)}(:, 1:sub_sample:end);
end

% Funcion original de ds-opt: calcula el atractor comun, desplaza cada
% demostracion para que acabe en el, y fuerza velocidad nula al final.
[Data, Data_sh, att, x0_all, dt, data] = processDataStructure(data);
end
