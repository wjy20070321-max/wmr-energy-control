function sim = simulate_closed_loop(t_end, controller_id, scenario, p)
%SIMULATE_CLOSED_LOOP Run outer controller plus the unified plant.
arguments
    t_end (1,1) double {mustBePositive}
    controller_id (1,1) string
    scenario (1,1) struct
    p (1,1) struct
end
layout = coupled_plant_state_layout();
n_steps = floor(t_end / p.Ts) + 1;
t = (0:n_steps-1).' * p.Ts;
x = zeros(n_steps, layout.n_states);
x(1, :) = coupled_plant_initial_state(p).';
if isfield(scenario, 'vdc_initial_scale')
    x(1, layout.vdc) = scenario.vdc_initial_scale * p.battery.vdc0;
end
torque_log = zeros(n_steps, 2);
ref_log = zeros(n_steps, 5);
slip_log = zeros(n_steps, 2);
force_log = zeros(n_steps, 2);
current_log = zeros(n_steps, 4);
p_battery = zeros(n_steps, 1);
p_slip = zeros(n_steps, 1);
outer_error = zeros(n_steps, 3);
fallback = false(n_steps, 1);
solver_time = zeros(n_steps, 1);
solver_iterations = zeros(n_steps, 1);
controller_state = outer_controller_init(controller_id);
foc_state.left = foc_current_controller_init();
foc_state.right = foc_current_controller_init();
held_torque = [0.0; 0.0];
next_outer = 0.0;
for k = 1:n_steps-1
    tk = t(k);
    ref = reference_trajectory(tk, scenario.path_id, scenario);
    if tk + 1e-12 >= next_outer
        tic;
        [held_torque, controller_state, info] = outer_controller_step(controller_id, tk, x(k, :).', ref, controller_state, p, scenario);
        solver_time(k) = toc;
        next_outer = next_outer + p.outer.Ts;
        outer_error(k, :) = [info.e_long, info.e_lat, info.e_psi];
        fallback(k) = isfield(info, 'solve_status') && info.solve_status == "fallback";
        solver_iterations(k) = info.solver_iterations;
    end
    torque_log(k, :) = held_torque.';
    ref_log(k, :) = [ref.X, ref.Y, ref.psi, ref.v, ref.yaw_rate];
    p_local = p;
    if isfield(scenario, 'mass_scale')
        p_local.chassis.mass = p.chassis.mass * scenario.mass_scale;
        p_local.chassis.wheel_inertia = p.chassis.wheel_inertia * scenario.mass_scale;
    end
    if isfield(scenario, 'inertia_scale')
        p_local.chassis.yaw_inertia = p.chassis.yaw_inertia * scenario.inertia_scale;
    end
    p_local.auxiliary_power_fn = scenario.auxiliary_power_fn;
    p_local.chassis.slip_law = scenario.slip_law;
    [x_next, foc_state, aux] = coupled_plant_step(tk, x(k, :).', foc_state, held_torque, scenario.adhesion_fn, scenario.disturbance_fn, p_local);
    x(k + 1, :) = x_next.';
    slip_log(k, :) = [aux.chassis.slip_l, aux.chassis.slip_r];
    force_log(k, :) = [aux.chassis.force_l, aux.chassis.force_r];
    current_log(k, :) = [x(k, layout.id_l), x(k, layout.iq_l), x(k, layout.id_r), x(k, layout.iq_r)];
    p_battery(k) = aux.p_battery;
    p_slip(k) = aux.p_slip;
end
ref = reference_trajectory(t(end), scenario.path_id, scenario);
ref_log(end, :) = [ref.X, ref.Y, ref.psi, ref.v, ref.yaw_rate];
torque_log(end, :) = held_torque.';
p_final = p;
p_final.auxiliary_power_fn = scenario.auxiliary_power_fn;
p_final.chassis.slip_law = scenario.slip_law;
[~, aux] = coupled_plant_rhs(t(end), x(end, :).', [0; 0], [0; 0], scenario.adhesion_fn, scenario.disturbance_fn, p_final);
slip_log(end, :) = [aux.chassis.slip_l, aux.chassis.slip_r];
force_log(end, :) = [aux.chassis.force_l, aux.chassis.force_r];
p_battery(end) = aux.p_battery;
p_slip(end) = aux.p_slip;
sim.evidence_label = "SIMULATED";
sim.parameter_status = p.parameter_status;
sim.controller_id = controller_id;
sim.scenario_id = scenario.id;
sim.seed = scenario.seed;
sim.t = t;
sim.x = x;
sim.ref = ref_log;
sim.torque = torque_log;
sim.slip = slip_log;
sim.force = force_log;
sim.current = current_log;
sim.p_battery = p_battery;
sim.p_slip = p_slip;
sim.outer_error = outer_error;
sim.fallback = fallback;
sim.solver_time_s = solver_time;
sim.solver_iterations = solver_iterations;
sim.X = x(:, layout.X);
sim.Y = x(:, layout.Y);
sim.psi = x(:, layout.psi);
sim.v = x(:, layout.v);
sim.yaw_rate = x(:, layout.yaw_rate);
sim.vdc = x(:, layout.vdc);
sim.omega_l = x(:, layout.omega_l);
sim.omega_r = x(:, layout.omega_r);
end
