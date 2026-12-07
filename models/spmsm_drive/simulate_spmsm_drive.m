function sim = simulate_spmsm_drive(t_eval, u_ref_fn, load_torque_fn, vdc_fn, p)
%SIMULATE_SPMSM_DRIVE Simulate an averaged-inverter SPMSM drive.

arguments
    t_eval (:,1) double {mustBeFinite, mustBeNonnegative}
    u_ref_fn (1,1) function_handle
    load_torque_fn (1,1) function_handle
    vdc_fn (1,1) function_handle
    p (1,1) struct
end

if numel(t_eval) < 2 || any(diff(t_eval) <= 0)
    error('spmsm_drive:TimeVector', 't_eval must be strictly increasing.');
end

x0 = [p.id0; p.iq0; p.omega_m0; p.theta_e0];
opts = odeset('RelTol', 1e-8, 'AbsTol', [1e-8, 1e-8, 1e-8, 1e-9]);
[t, x] = ode15s(@(time, state) spmsm_dq_dynamics( ...
    time, state, u_ref_fn, load_torque_fn, vdc_fn, p), t_eval, x0, opts);

n = numel(t);
torque_e = zeros(n, 1);
vdc = zeros(n, 1);
voltage_scale = zeros(n, 1);
energy_residual = zeros(n, 1);
for k = 1:n
    [~, aux] = spmsm_dq_dynamics(t(k), x(k, :).', ...
        u_ref_fn, load_torque_fn, vdc_fn, p);
    torque_e(k) = aux.torque_e;
    vdc(k) = aux.vdc;
    voltage_scale(k) = aux.inverter.scale;
    energy_residual(k) = aux.electromagnetic_balance_residual;
end

sim.evidence_label = "SIMULATED";
sim.parameter_status = p.parameter_status;
sim.t = t;
sim.id = x(:, 1);
sim.iq = x(:, 2);
sim.omega_m = x(:, 3);
sim.theta_e = x(:, 4);
sim.torque_e = torque_e;
sim.vdc = vdc;
sim.voltage_scale = voltage_scale;
sim.energy_balance_residual = energy_residual;
end

