function T = run_convergence_study()
%RUN_CONVERGENCE_STUDY Numerical convergence checks for the SIMULATED study.
% Each factor is varied around the frozen baseline while the full coupled
% plant, controller P, scenario S6, and seed 11001 remain fixed.
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, '02_models', 'battery_dc_bus'));
addpath(fullfile(project_root, '02_models', 'spmsm_drive'));
addpath(fullfile(project_root, '02_models', 'differential_drive'));
addpath(fullfile(project_root, '02_models', 'coupled_plant'));
addpath(fullfile(project_root, '03_controllers', 'foc'));
addpath(fullfile(project_root, '03_controllers', 'outer'));
addpath(fullfile(project_root, '04_experiments'));
addpath(fullfile(project_root, '06_analysis'));

baseline = default_outer_controller_params(default_coupled_plant_params());
specs = {
    "plant_step", [5e-5, 1e-4, 2e-4], "s";
    "outer_period", [0.01, 0.02, 0.04], "s";
    "prediction_horizon", [2, 3, 5], "steps";
    "optimizer_iterations", [4, 8, 12], "iterations"};
rows = cell(0, 10);
for si = 1:size(specs, 1)
    factor = specs{si, 1};
    values = specs{si, 2};
    for vi = 1:numel(values)
        p = baseline;
        switch factor
            case "plant_step"
                p.Ts = values(vi);
                p.current_loop.Ts = values(vi);
            case "outer_period"
                p.outer.Ts = values(vi);
            case "prediction_horizon"
                p.outer.prediction_horizon = values(vi);
            case "optimizer_iterations"
                p.outer.optimizer_iterations = values(vi);
        end
        scenario = scenario_definition("S6", 11001, p);
        sim = simulate_closed_loop(1.0, "P", scenario, p);
        m = compute_metrics(sim);
        rows(end + 1, :) = {factor, values(vi), specs{si, 3}, ...
            m.position_rmse, m.energy_Wh_per_m, m.slip_energy_J, ...
            m.min_vdc_V, m.fallback_fraction, m.solve_time_p95_ms, ...
            m.numerical_failure}; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'factor','value','unit', ...
    'position_rmse_m','energy_Wh_per_m','slip_energy_J','min_vdc_V', ...
    'fallback_fraction','solver_time_p95_ms','numerical_failure'});
out_dir = fullfile(project_root, '05_data', 'processed');
if ~isfolder(out_dir), mkdir(out_dir); end
writetable(T, fullfile(out_dir, 'convergence_simulated.csv'));
end
