function sim = simulate_battery_dc_bus(t_eval, i_load_fn, p)
%SIMULATE_BATTERY_DC_BUS Simulate the battery/DC-bus subsystem.

arguments
    t_eval (:,1) double {mustBeFinite, mustBeNonnegative}
    i_load_fn (1,1) function_handle
    p (1,1) struct
end

if numel(t_eval) < 2 || any(diff(t_eval) <= 0)
    error('battery_dc_bus:TimeVector', 't_eval must be strictly increasing.');
end

x0 = [p.soc0; p.vp0; p.vdc0];
opts = odeset('RelTol', 1e-8, 'AbsTol', [1e-10, 1e-9, 1e-7]);
[t, x] = ode15s(@(time, state) battery_dc_bus_dynamics( ...
    time, state, i_load_fn, p), t_eval, x0, opts);

n = numel(t);
i_b = zeros(n, 1);
i_load = zeros(n, 1);
voc = zeros(n, 1);
energy_residual = zeros(n, 1);
for k = 1:n
    [~, aux] = battery_dc_bus_dynamics(t(k), x(k, :).', i_load_fn, p);
    i_b(k) = aux.i_b;
    i_load(k) = aux.i_load;
    voc(k) = aux.voc;
    energy_residual(k) = aux.energy_balance_residual;
end

sim.evidence_label = "SIMULATED";
sim.parameter_status = p.parameter_status;
sim.t = t;
sim.soc = x(:, 1);
sim.vp = x(:, 2);
sim.vdc = x(:, 3);
sim.voc = voc;
sim.i_b = i_b;
sim.i_load = i_load;
sim.energy_balance_residual = energy_residual;
end

