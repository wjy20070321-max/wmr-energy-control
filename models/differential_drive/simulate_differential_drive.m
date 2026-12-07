function sim = simulate_differential_drive(t_eval, torque_fn, adhesion_fn, ...
    disturbance_fn, p)
%SIMULATE_DIFFERENTIAL_DRIVE Simulate the chassis/slip subsystem.

arguments
    t_eval (:,1) double {mustBeFinite, mustBeNonnegative}
    torque_fn (1,1) function_handle
    adhesion_fn (1,1) function_handle
    disturbance_fn (1,1) function_handle
    p (1,1) struct
end

if numel(t_eval) < 2 || any(diff(t_eval) <= 0)
    error('drive:TimeVector', 't_eval must be strictly increasing.');
end

x0 = [p.initial_pose(:); p.initial_speed; p.initial_yaw_rate; ...
    p.initial_wheel_speed(:)];
opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-9);
[t, x] = ode45(@(time, state) differential_drive_slip_dynamics( ...
    time, state, torque_fn, adhesion_fn, disturbance_fn, p), t_eval, x0, opts);

n = numel(t);
slip = zeros(n, 2);
force = zeros(n, 2);
p_slip = zeros(n, 1);
energy_residual = zeros(n, 1);
for k = 1:n
    [~, aux] = differential_drive_slip_dynamics(t(k), x(k, :).', ...
        torque_fn, adhesion_fn, disturbance_fn, p);
    slip(k, :) = [aux.slip_l, aux.slip_r];
    force(k, :) = [aux.force_l, aux.force_r];
    p_slip(k) = aux.p_slip;
    energy_residual(k) = aux.energy_balance_residual;
end

sim.evidence_label = "SIMULATED";
sim.parameter_status = p.parameter_status;
sim.t = t;
sim.X = x(:, 1);
sim.Y = x(:, 2);
sim.psi = x(:, 3);
sim.v = x(:, 4);
sim.yaw_rate = x(:, 5);
sim.omega_l = x(:, 6);
sim.omega_r = x(:, 7);
sim.slip_l = slip(:, 1);
sim.slip_r = slip(:, 2);
sim.force_l = force(:, 1);
sim.force_r = force(:, 2);
sim.p_slip = p_slip;
sim.energy_balance_residual = energy_residual;
end

