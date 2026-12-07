function table_out = run_batch_experiments(mode)
%RUN_BATCH_EXPERIMENTS Generate reproducible SIMULATED controller/scenario logs.
% mode='smoke' is quick; 'calibration' and 'confirmatory' use the frozen IDs.
if nargin < 1, mode = "smoke"; end
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, '02_models', 'battery_dc_bus'));
addpath(fullfile(project_root, '02_models', 'spmsm_drive'));
addpath(fullfile(project_root, '02_models', 'differential_drive'));
addpath(fullfile(project_root, '02_models', 'coupled_plant'));
addpath(fullfile(project_root, '03_controllers', 'foc'));
addpath(fullfile(project_root, '03_controllers', 'outer'));
addpath(fullfile(project_root, '04_experiments'));
addpath(fullfile(project_root, '06_analysis'));
p = default_outer_controller_params(default_coupled_plant_params());
switch lower(string(mode))
    case {"smoke", "smoke_v2", "smoke_v3"}
        controllers = ["B0", "B1", "B2", "B3", "B4", "P"];
        scenarios = ["S1", "S2", "S3", "S6", "S7"];
        seeds = 21001;
        t_end = 0.8;
    case {"calibration_quick", "calibration_quick_v2"}
        controllers = ["B0", "B1", "B2", "B3", "B4", "P"];
        scenarios = ["S2", "S3", "S6"];
        seeds = 11001:11002;
        t_end = 1.0;
    case "calibration"
        controllers = ["B0", "B1", "B2", "B3", "B4", "P"];
        scenarios = ["S1", "S2", "S3", "S4", "S5", "S6", "S7"];
        seeds = 11001:11003;
        t_end = 2.0;
    case "confirmatory"
        % Frozen protocol: S1 has three deterministic paths; S2-S5 and S7
        % use 30 paired seeds; S6 uses 100 paired seeds. This yields
        % 1518 controller-scenario runs across six controllers.
        controllers = ["B0", "B1", "B2", "B3", "B4", "P"];
        scenarios = ["S1", "S2", "S3", "S4", "S5", "S6", "S7"];
        seeds = 21001:21030;
        t_end = 3.0;
    otherwise
        controllers = ["B0", "B1", "B2", "B3", "B4", "P"];
        scenarios = ["S1", "S2", "S3", "S4", "S5", "S6", "S7"];
        seeds = 21001:21030;
        t_end = 3.0;
end
out_dir = fullfile(project_root, '05_data', 'raw', ['batch_' char(string(mode))]);
if ~isfolder(out_dir), mkdir(out_dir); end
metrics_cell = cell(1, 0);
row_count = 0;
for si = 1:numel(scenarios)
    if scenarios(si) == "S1"
        seed_list = 21001:21003;
    elseif scenarios(si) == "S6"
        seed_list = 22001:22100;
    elseif scenarios(si) == "S7"
        seed_list = 23001:23030;
    else
        seed_list = seeds;
    end
    for seed = seed_list
        scenario = scenario_definition(scenarios(si), seed, p);
        for ci = 1:numel(controllers)
            sim = simulate_closed_loop(t_end, controllers(ci), scenario, p);
            metrics = compute_metrics(sim);
            row_count = row_count + 1;
            metrics_cell{row_count} = metrics;
            run_id = sprintf('%s_%s_%05d', controllers(ci), scenarios(si), seed);
            save(fullfile(out_dir, [run_id '.mat']), 'sim', 'metrics', 'scenario', 'p', '-v7.3');
        end
    end
end
table_out = struct2table([metrics_cell{:}]);
writetable(table_out, fullfile(project_root, '05_data', 'processed', ['metrics_' char(string(mode)) '.csv']));
end
