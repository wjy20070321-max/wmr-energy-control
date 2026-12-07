function sim = simulate_coupled_plant(t_end, torque_ref_fn, adhesion_fn, ...
    disturbance_fn, p)
%SIMULATE_COUPLED_PLANT Simulate the unified plant with held torque references.

arguments
    t_end (1,1) double {mustBeFinite, mustBePositive}
    torque_ref_fn (1,1) function_handle
    adhesion_fn (1,1) function_handle
    disturbance_fn (1,1) function_handle
    p (1,1) struct
end

n_steps = floor(t_end / p.Ts) + 1;
t = (0:n_steps-1).' * p.Ts;
layout = coupled_plant_state_layout();
x = zeros(n_steps, layout.n_states);
x(1, :) = coupled_plant_initial_state(p).';

controller_state.left = foc_current_controller_init();
controller_state.right = foc_current_controller_init();
torque_ref_log = zeros(n_steps, 2);
i_b = zeros(n_steps, 1);
p_slip = zeros(n_steps, 1);

for k = 1:n_steps-1
    torque_ref_log(k, :) = torque_ref_fn(t(k), x(k, :).').';
    [x_next, controller_state, aux] = coupled_plant_step( ...
        t(k), x(k, :).', controller_state, torque_ref_log(k, :).', ...
        adhesion_fn, disturbance_fn, p);
    x(k + 1, :) = x_next.';
    i_b(k) = aux.i_b;
    p_slip(k) = aux.p_slip;
end
torque_ref_log(end, :) = torque_ref_fn(t(end), x(end, :).').';
[~, aux_end] = coupled_plant_rhs(t(end), x(end, :).', ...
    [0.0; 0.0], [0.0; 0.0], adhesion_fn, disturbance_fn, p);
i_b(end) = aux_end.i_b;
p_slip(end) = aux_end.p_slip;

sim.evidence_label = "SIMULATED";
sim.parameter_status = p.parameter_status;
sim.t = t;
sim.x = x;
sim.torque_ref = torque_ref_log;
sim.soc = x(:, layout.soc);
sim.vdc = x(:, layout.vdc);
sim.X = x(:, layout.X);
sim.Y = x(:, layout.Y);
sim.psi = x(:, layout.psi);
sim.v = x(:, layout.v);
sim.yaw_rate = x(:, layout.yaw_rate);
sim.omega_l = x(:, layout.omega_l);
sim.omega_r = x(:, layout.omega_r);
sim.i_b = i_b;
sim.p_slip = p_slip;
end
