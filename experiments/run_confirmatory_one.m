function result = run_confirmatory_one(controller_id, scenario_id, seed, p)
%RUN_CONFIRMATORY_ONE Pure worker function for one frozen SIMULATED run.
scenario = scenario_definition(scenario_id, seed, p);
sim = simulate_closed_loop(3.0, controller_id, scenario, p);
result.sim = sim;
result.metrics = compute_metrics(sim);
result.scenario = scenario;
result.controller_id = controller_id;
result.scenario_id = scenario_id;
result.seed = seed;
end
