function scenario = scenario_definition(scenario_id, seed, p)
%SCENARIO_DEFINITION Deterministic disturbance and adhesion scenarios.
if nargin < 2, seed = 21001; end
scenario_id = upper(string(scenario_id));
rng(seed, 'twister');
scenario.id = scenario_id;
scenario.seed = seed;
scenario.path_id = "figure8";
scenario.path_speed = 0.45;
scenario.adhesion_fn = @(~, ~) [p.chassis.mu_nominal; p.chassis.mu_nominal];
scenario.disturbance_fn = @(~, ~) [0.0; 0.0];
scenario.auxiliary_power_fn = @(~, ~) 0.0;
scenario.vdc_initial_scale = 1.0;
scenario.slip_law = "main_linear_saturation";
scenario.randomization = struct();
switch scenario_id
    case "S1"
        % Three deterministic nominal trajectories are represented by the
        % frozen S1 seeds so nominal performance is not path-specific.
        if seed == 21001
            scenario.path_id = "figure8";
        elseif seed == 21002
            scenario.path_id = "circle";
        else
            scenario.path_id = "s";
        end
    case "S2"
        scenario.path_id = "circle";
        scenario.vdc_initial_scale = 0.75 + 0.15 * rand();
        t_on = 0.55 + 0.30 * rand();
        t_relief = t_on + 0.55 + 0.35 * rand();
        load_power = 750.0 + 350.0 * rand();
        relief_fraction = 0.40 + 0.20 * rand();
        scenario.auxiliary_power_fn = @(t, ~) load_power * ( ...
            double(t > t_on) - relief_fraction * double(t > t_relief));
        scenario.randomization = struct('vdc_initial_scale', scenario.vdc_initial_scale, ...
            't_on', t_on, 't_relief', t_relief, 'load_power_W', load_power, ...
            'relief_fraction', relief_fraction);
    case "S3"
        scenario.path_id = "s";
        scenario.path_speed = 0.55 + 0.20 * rand();
        mu_initial = 0.72 + 0.14 * rand();
        mu_left_final = 0.03 + 0.05 * rand();
        mu_right_final = 0.08 + 0.08 * rand();
        t_transition = 0.65 + 0.30 * rand();
        scenario.adhesion_fn = @(t, ~) [ ...
            mu_initial + (mu_left_final - mu_initial) * double(t > t_transition); ...
            mu_initial + (mu_right_final - mu_initial) * double(t > t_transition)];
        scenario.randomization = struct('path_speed_mps', scenario.path_speed, ...
            'mu_initial', mu_initial, ...
            'mu_left_final', mu_left_final, 'mu_right_final', mu_right_final, ...
            't_transition', t_transition);
    case "S4"
        scenario.path_id = "figure8";
        scenario.mass_scale = 1.0 + 0.3 * (2.0 * rand() - 1.0);
        scenario.inertia_scale = 1.0 + 0.3 * (2.0 * rand() - 1.0);
        phase = 2.0 * pi * rand();
        force_amplitude = 0.6 + 0.4 * rand();
        moment_amplitude = 0.06 + 0.04 * rand();
        scenario.disturbance_fn = @(t, ~) [force_amplitude * sin(0.7 * t + phase); ...
            moment_amplitude * cos(0.5 * t + 0.5 * phase)];
        scenario.randomization = struct('mass_scale', scenario.mass_scale, ...
            'inertia_scale', scenario.inertia_scale, 'phase', phase, ...
            'force_amplitude_N', force_amplitude, ...
            'moment_amplitude_Nm', moment_amplitude);
    case "S5"
        scenario.path_id = "s";
        scenario.path_speed = 0.30 + 0.25 * rand();
        scenario.randomization = struct('path_speed_mps', scenario.path_speed);
    case "S6"
        scenario.path_id = "circle";
        scenario.vdc_initial_scale = 0.70 + 0.10 * rand();
        mu_initial = 0.66 + 0.12 * rand();
        mu_left_final = 0.18 + 0.12 * rand();
        mu_right_final = 0.30 + 0.15 * rand();
        t_transition = 0.50 + 0.30 * rand();
        load_power = 900.0 + 400.0 * rand();
        force_amplitude = 0.8 + 0.4 * rand();
        moment_amplitude = 0.08 + 0.08 * rand();
        phase = 2.0 * pi * rand();
        scenario.adhesion_fn = @(t, ~) [ ...
            mu_initial + (mu_left_final - mu_initial) * double(t > t_transition); ...
            mu_initial + (mu_right_final - mu_initial) * double(t > t_transition)];
        scenario.auxiliary_power_fn = @(t, ~) load_power * double(t > t_transition);
        scenario.disturbance_fn = @(t, ~) [force_amplitude * sin(1.3 * t + phase); ...
            moment_amplitude * cos(0.8 * t + 0.5 * phase)];
        scenario.randomization = struct('vdc_initial_scale', scenario.vdc_initial_scale, ...
            'mu_initial', mu_initial, 'mu_left_final', mu_left_final, ...
            'mu_right_final', mu_right_final, 't_transition', t_transition, ...
            'load_power_W', load_power, 'force_amplitude_N', force_amplitude, ...
            'moment_amplitude_Nm', moment_amplitude, 'phase', phase);
    case "S7"
        scenario.path_id = "unseen";
        scenario.path_speed = 0.47 + 0.10 * rand();
        mu_left_mean = 0.60 + 0.12 * rand();
        mu_right_mean = 0.52 + 0.14 * rand();
        mu_left_amplitude = 0.08 + 0.07 * rand();
        mu_right_amplitude = 0.07 + 0.06 * rand();
        force_amplitude = 1.2 + 0.6 * rand();
        moment_amplitude = 0.10 + 0.10 * rand();
        phase = 2.0 * pi * rand();
        scenario.adhesion_fn = @(t, ~) [mu_left_mean + mu_left_amplitude * sin(1.7 * t + phase); ...
            mu_right_mean + mu_right_amplitude * cos(1.1 * t + 0.5 * phase)];
        scenario.disturbance_fn = @(t, ~) [force_amplitude * sign(sin(2.3 * t + phase)); ...
            moment_amplitude * sign(cos(1.7 * t + 0.5 * phase))];
        scenario.slip_law = "ood_cubic_saturation";
        scenario.randomization = struct('path_speed_mps', scenario.path_speed, ...
            'mu_left_mean', mu_left_mean, 'mu_right_mean', mu_right_mean, ...
            'mu_left_amplitude', mu_left_amplitude, ...
            'mu_right_amplitude', mu_right_amplitude, ...
            'force_amplitude_N', force_amplitude, ...
            'moment_amplitude_Nm', moment_amplitude, 'phase', phase);
end
scenario.evidence_label = "SIMULATED";
scenario.parameter_status = p.parameter_status;
end
