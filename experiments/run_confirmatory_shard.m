function T = run_confirmatory_shard(shard_id, n_shards)
%RUN_CONFIRMATORY_SHARD Execute one deterministic shard of the frozen matrix.
% Shards are independent directories so parallel execution cannot overwrite
% raw logs. The merged table must contain exactly 1518 rows.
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
out_dir = fullfile(project_root, '05_data', 'raw', sprintf('batch_confirmatory_v2_shard_%02d', shard_id));
if ~isfolder(out_dir), mkdir(out_dir); end
metrics_cell = cell(1, numel(selected));
result_cell = cell(1, numel(selected));
pool = gcp('nocreate');
if isempty(pool)
    parpool('local', min(8, max(1, numel(selected))));
end
parfor j = 1:numel(selected)
    item = run_list(selected(j), :);
    controller_id = string(item{1});
    scenario_id = string(item{2});
    seed = item{3};
    result_cell{j} = run_confirmatory_one(controller_id, scenario_id, seed, p);
end
for j = 1:numel(result_cell)
    result = result_cell{j};
    metrics_cell{j} = result.metrics;
    run_id = sprintf('%s_%s_%05d', result.controller_id, result.scenario_id, result.seed);
    sim = result.sim; %#ok<NASGU>
    metrics = result.metrics; %#ok<NASGU>
    scenario = result.scenario; %#ok<NASGU>
    save(fullfile(out_dir, [run_id '.mat']), 'sim', 'metrics', 'scenario', 'p', '-v7.3');
end
if isempty(metrics_cell)
    T = table();
else
    T = struct2table([metrics_cell{:}]);
end
writetable(T, fullfile(out_dir, sprintf('metrics_shard_%02d.csv', shard_id)));
end
