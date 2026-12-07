function table_out = run_parameter_sensitivity()
%RUN_PARAMETER_SENSITIVITY Compact numerical robustness sweep.
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, '02_models', 'battery_dc_bus'));
addpath(fullfile(project_root, '02_models', 'spmsm_drive'));
addpath(fullfile(project_root, '02_models', 'differential_drive'));
addpath(fullfile(project_root, '02_models', 'coupled_plant'));
addpath(fullfile(project_root, '03_controllers', 'foc'));
addpath(fullfile(project_root, '03_controllers', 'outer'));
addpath(fullfile(project_root, '04_experiments'));
addpath(fullfile(project_root, '06_analysis'));
base = default_outer_controller_params(default_coupled_plant_params());
factors = {"mass_scale", 0.7:0.1:1.3; "mu_scale", 0.55:0.09:1.0; "vdc_scale", 0.75:0.05:1.0; "Ts_outer_scale", [0.5, 0.75, 1.0, 1.5, 2.0]};
rows = struct([]);
idx = 0;
for f = 1:size(factors, 1)
    for value = factors{f, 2}
        p = base;
        scenario = scenario_definition("S6", 24001, p);
        switch factors{f, 1}
            case "mass_scale"
                scenario.mass_scale = value;
                scenario.inertia_scale = value;
            case "mu_scale"
                scenario.adhesion_fn = @(t, ~) value * [0.72 - 0.48 * double(t > 0.7); 0.72 - 0.32 * double(t > 0.7)];
            case "vdc_scale"
                scenario.vdc_initial_scale = value;
            case "Ts_outer_scale"
                p.outer.Ts = p.outer.Ts * value;
        end
        sim = simulate_closed_loop(0.8, "P", scenario, p);
        m = compute_metrics(sim);
        idx = idx + 1;
        rows(idx).factor = factors{f, 1};
        rows(idx).value = value;
        rows(idx).position_rmse = m.position_rmse;
        rows(idx).energy_Wh_per_m = m.energy_Wh_per_m;
        rows(idx).slip_energy_J = m.slip_energy_J;
        rows(idx).min_vdc_V = m.min_vdc_V;
        rows(idx).fallback_fraction = m.fallback_fraction;
        rows(idx).numerical_failure = m.numerical_failure;
        rows(idx).evidence_label = "SIMULATED";
    end
end
table_out = struct2table(rows);
out_dir = fullfile(project_root, '05_data', 'processed');
writetable(table_out, fullfile(out_dir, 'parameter_sensitivity_simulated.csv'));
end
