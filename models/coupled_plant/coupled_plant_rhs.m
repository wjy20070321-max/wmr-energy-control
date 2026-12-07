function [dx, aux] = coupled_plant_rhs(t, x, u_dq_l, u_dq_r, ...
    adhesion_fn, disturbance_fn, p)
%COUPLED_PLANT_RHS Unified battery, two PMSMs, FOC outputs, and chassis.

layout = coupled_plant_state_layout();
if numel(x) ~= layout.n_states
    error('coupled:StateSize', 'Unified plant state must contain 16 elements.');
end

soc = x(layout.soc);
vp = x(layout.vp);
vdc = x(layout.vdc);
id = [x(layout.id_l); x(layout.id_r)];
iq = [x(layout.iq_l); x(layout.iq_r)];
omega_m = [x(layout.omega_l); x(layout.omega_r)];

u_dq_l = u_dq_l(:);
u_dq_r = u_dq_r(:);
if numel(u_dq_l) ~= 2 || numel(u_dq_r) ~= 2
    error('coupled:VoltageSize', 'Each motor voltage command must contain [ud; uq].');
end

omega_e = p.motor.pole_pairs * omega_m;
did = ([u_dq_l(1); u_dq_r(1)] - p.motor.Rs .* id ...
    + omega_e .* p.motor.Lq .* iq) / p.motor.Ld;
diq = ([u_dq_l(2); u_dq_r(2)] - p.motor.Rs .* iq ...
    - omega_e .* (p.motor.Ld .* id + p.motor.psi_f)) / p.motor.Lq;
torque_e = 1.5 * p.motor.pole_pairs .* (p.motor.psi_f .* iq ...
    + (p.motor.Ld - p.motor.Lq) .* id .* iq);

motor_power = 1.5 * ([u_dq_l(1); u_dq_r(1)] .* id ...
    + [u_dq_l(2); u_dq_r(2)] .* iq);
dc_power = zeros(2, 1);
for k = 1:2
    if motor_power(k) >= 0.0
        dc_power(k) = motor_power(k) / p.inverter_efficiency;
    else
        dc_power(k) = motor_power(k) * p.regenerative_efficiency;
    end
end
auxiliary_power = p.auxiliary_power;
if isfield(p, 'auxiliary_power_fn')
    auxiliary_power = p.auxiliary_power_fn(t, x);
end
i_load = (sum(dc_power) + auxiliary_power) / max(vdc, p.vdc_floor);

voc = battery_ocv(soc, p.battery);
i_b = (voc - vp - vdc) / p.battery.R0;
dsoc = -i_b / (3600.0 * p.battery.Q_Ah);
dvp = -vp / (p.battery.R1 * p.battery.C1) + i_b / p.battery.C1;
dvdc = (i_b - i_load) / p.battery.Cdc;

x_chassis = [x(layout.X:layout.psi); x(layout.v:layout.omega_r)];
[dx_chassis, chassis_aux] = differential_drive_slip_dynamics( ...
    t, x_chassis, @(~, ~) torque_e, adhesion_fn, disturbance_fn, p.chassis);

dx = zeros(layout.n_states, 1);
dx(layout.soc) = dsoc;
dx(layout.vp) = dvp;
dx(layout.vdc) = dvdc;
dx(layout.id_l) = did(1);
dx(layout.iq_l) = diq(1);
dx(layout.theta_l) = omega_e(1);
dx(layout.id_r) = did(2);
dx(layout.iq_r) = diq(2);
dx(layout.theta_r) = omega_e(2);
dx(layout.X:layout.omega_r) = dx_chassis;

if nargout > 1
    aux.voc = voc;
    aux.i_b = i_b;
    aux.i_load = i_load;
    aux.auxiliary_power = auxiliary_power;
    aux.dc_power = dc_power;
    aux.motor_power = motor_power;
    aux.torque_e = torque_e;
    aux.vdc = vdc;
    aux.chassis = chassis_aux;
    aux.p_battery = vdc * i_b;
    aux.p_slip = chassis_aux.p_slip;
    aux.p_copper = 1.5 * p.motor.Rs * sum(id.^2 + iq.^2);
    aux.p_inverter_loss = sum(abs(motor_power)) * (1.0 - p.inverter_efficiency);
end
end
