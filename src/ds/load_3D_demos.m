function [Data, Data_sh, att, x0_all, dt, data] = load_3D_demos(ds_opt_dir, dataset_file, traj_ids, sub_sample)
%LOAD_3D_DEMOS Loads 3D demonstrations from ds-opt/datasets deterministically.
%
%   [Data, Data_sh, att, x0_all, dt, data] = load_3D_demos(ds_opt_dir, file, traj_ids, sub_sample)
%
%   Same as load_dataset_DS (ds-opt) but:
%     - it lets you choose WHICH trajectories are used (traj_ids) instead of
%       picking them at random with randsample (which also needs the
%       Statistics Toolbox),
%     - it accepts any .mat file in the datasets folder.
%
%   Inputs
%     ds_opt_dir   : path to the ds-opt folder
%     dataset_file : e.g. '3D_viapoint_3.mat'
%     traj_ids     : indices of the demonstrations to use (empty = all)
%     sub_sample   : temporal sub-sampling (3-5 for real data at 100 Hz)
%
%   Outputs (same format as ds-opt)
%     Data    : [x; x_dot] (6 x N) with all demonstrations concatenated
%     Data_sh : same, shifted so that the attractor is at the origin
%     att     : attractor (3x1) = mean of the end points
%     x0_all  : starting points of each demonstration (3 x n_demos)
%     dt      : estimated sampling period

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

% Original ds-opt function: computes the common attractor, shifts each
% demonstration so that it ends there, and forces zero final velocity.
[Data, Data_sh, att, x0_all, dt, data] = processDataStructure(data);
end
