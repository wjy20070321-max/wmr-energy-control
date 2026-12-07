function T = run_confirmatory_v3_shard(shard_id, n_shards)
%RUN_CONFIRMATORY_V3_SHARD Execute one shard with seed-varying scenarios.
% V3 corrects pseudoreplication in V2 while preserving every V2 artifact.
arguments
    shard_id (1,1) double {mustBeInteger,mustBePositive}
    n_shards (1,1) double {mustBeInteger,mustBePositive}
end
if shard_id > n_shards
    error('shard_id must not exceed n_shards');
end
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, '02_models', 'battery_dc_bus'));
addpath(fullfile(project_root, '02_models', 'spmsm_drive'));
addpath(fullfile(project_root, '02_models', 'differential_drive'));
addpath(fullfile(project_root, '02_models', 'coupled_plant'));
addpath(fullfile(project_root, '03_controllers', 'foc'));
addpath(fullfile(project_root, '03_controllers', 'outer'));
addpath(fullfile(project_root, '04_experiments'));
addpath(fullfile(project_root, '06_analysis'));

controllers = ["B0", "B1", "B2", "B3", "B4", "P"];
scenarios = ["S1", "S2", "S3", "S4", "S5", "S6", "S7"];
run_list = cell(0, 3);
for si = 1:numel(scenarios)
    if scenarios(si) == "S1"
        seed_list = 21001:21003;
    elseif scenarios(si) == "S6"
        seed_list = 22001:22100;
    elseif scenarios(si) == "S7"
        seed_list = 23001:23030;
    else
        seed_list = 21001:21030;
    end
    for seed = seed_list
        for ci = 1:numel(controllers)
            run_list(end + 1, :) = {controllers(ci), scenarios(si), seed}; %#ok<AGROW>
        end
    end
end
selected = (1:size(run_list, 1)).';
selected = selected(mod(selected - 1, n_shards) + 1 == shard_id);
p = default_outer_controller_params(default_coupled_plant_params());
out_dir = fullfile(project_root, '05_data', 'raw', ...
    sprintf('batch_confirmatory_v3_shard_%02d', shard_id));
if ~isfolder(out_dir), mkdir(out_dir); end
metrics_cell = cell(1, numel(selected));
pool = gcp('nocreate');
if isempty(pool)
    parpool('local', min(8, max(1, numel(selected))));
end
parfor j = 1:numel(selected)
    item = run_list(selected(j), :);
    metrics_cell{j} = run_confirmatory_v3_worker( ...
        string(item{1}), string(item{2}), item{3}, p, out_dir);
end
T = struct2table([metrics_cell{:}]);
writetable(T, fullfile(out_dir, sprintf('metrics_shard_%02d.csv', shard_id)));
end
