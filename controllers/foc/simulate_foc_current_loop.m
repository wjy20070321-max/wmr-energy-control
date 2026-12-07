function sim = simulate_foc_current_loop(t_end, current_ref_fn, ...
    load_torque_fn, vdc_fn, motor_p, ctrl_p)
%SIMULATE_FOC_CURRENT_LOOP Fixed-step FOC/SPMSM debug simulation.

arguments
    t_end (1,1) double {mustBeFinite, mustBePositive}
    current_ref_fn (1,1) function_handle
    load_torque_fn (1,1) function_handle
    vdc_fn (1,1) function_handle
    motor_p (1,1) struct
    ctrl_p (1,1) struct
end

n_steps = floor(t_end / ctrl_p.Ts) + 1;
t = (0:n_steps-1).' * ctrl_p.Ts;
x = zeros(n_steps, 4);
x(1, :) = [motor_p.id0, motor_p.iq0, motor_p.omega_m0, motor_p.theta_e0];

i_ref = zeros(n_steps, 2);
u_dq = zeros(n_steps, 2);
torque_e = zeros(n_steps, 1);
vdc = zeros(n_steps, 1);
voltage_saturated = false(n_steps, 1);
current_reference_limited = false(n_steps, 1);
integrator = zeros(n_steps, 2);

controller_state = foc_current_controller_init();
for k = 1:n_steps
    time = t(k);
    state = x(k, :).';
    i_ref(k, :) = current_ref_fn(time, state).';
    vdc(k) = vdc_fn(time, state);
    [u_command, controller_state_next, control_info] = ...
        foc_current_controller_step(i_ref(k, :).', state(1:2), ...
        state(3), vdc(k), motor_p, ctrl_p, controller_state);
    u_dq(k, :) = u_command.';
    voltage_saturated(k) = control_info.inverter.saturated;
    current_reference_limited(k) = control_info.current_reference_limited;
    integrator(k, :) = controller_state.integrator.';

    [~, motor_info] = spmsm_dq_dynamics(time, state, ...
        @(~, ~) u_dq(k, :).', load_torque_fn, vdc_fn, motor_p);
    torque_e(k) = motor_info.torque_e;

    if k < n_steps
        h = ctrl_p.Ts;
        held_voltage = u_dq(k, :).';
        f = @(tau, motor_state) spmsm_dq_dynamics(tau, motor_state, ...
            @(~, ~) held_voltage, load_torque_fn, vdc_fn, motor_p);
        k1 = f(time, state);
        k2 = f(time + 0.5 * h, state + 0.5 * h * k1);
        k3 = f(time + 0.5 * h, state + 0.5 * h * k2);
        k4 = f(time + h, state + h * k3);
        x(k + 1, :) = (state + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)).';
    end
    controller_state = controller_state_next;
end

sim.evidence_label = "SIMULATED";
sim.parameter_status = "SIMULATED_DECLARED_V1";
sim.t = t;
sim.id_ref = i_ref(:, 1);
sim.iq_ref = i_ref(:, 2);
sim.id = x(:, 1);
sim.iq = x(:, 2);
sim.omega_m = x(:, 3);
sim.theta_e = x(:, 4);
sim.ud = u_dq(:, 1);
sim.uq = u_dq(:, 2);
sim.torque_e = torque_e;
sim.vdc = vdc;
sim.voltage_saturated = voltage_saturated;
sim.current_reference_limited = current_reference_limited;
sim.integrator_d = integrator(:, 1);
sim.integrator_q = integrator(:, 2);
end
