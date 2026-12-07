function metrics = run_confirmatory_v3_worker(controller_id, scenario_id, seed, p, out_dir)
%RUN_CONFIRMATORY_V3_WORKER Run, save, and release one V3 simulation.
% Saving inside the worker avoids retaining every full time series in the
% client process until the entire shard completes.
result = run_confirmatory_one(controller_id, scenario_id, seed, p);
sim = result.sim; %#ok<NASGU>
metrics = result.metrics;
scenario = result.scenario; %#ok<NASGU>
run_id = sprintf('%s_%s_%05d', result.controller_id, result.scenario_id, result.seed);
save(fullfile(out_dir, [run_id '.mat']), 'sim', 'metrics', 'scenario', 'p', '-v7.3');
end
