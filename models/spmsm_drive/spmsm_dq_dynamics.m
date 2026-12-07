function [dx, aux] = spmsm_dq_dynamics(t, x, u_ref_fn, load_torque_fn, vdc_fn, p)
%SPMSM_DQ_DYNAMICS Averaged-inverter SPMSM model in the rotor dq frame.
%
% States:
%   x(1) = id, A
%   x(2) = iq, A
%   x(3) = mechanical rotor speed, rad/s
%   x(4) = electrical rotor angle, rad

if numel(x) ~= 4
    error('spmsm_drive:StateSize', 'State vector must contain [id; iq; omega_m; theta_e].');
end

id = x(1);
iq = x(2);
omega_m = x(3);

u_ref = u_ref_fn(t, x);
vdc = vdc_fn(t, x);
[u_dq, inverter] = average_inverter_dq(u_ref, vdc, p);
ud = u_dq(1);
uq = u_dq(2);

omega_e = p.pole_pairs * omega_m;
did = (ud - p.Rs * id + omega_e * p.Lq * iq) / p.Ld;
diq = (uq - p.Rs * iq - omega_e * (p.Ld * id + p.psi_f)) / p.Lq;

torque_e = 1.5 * p.pole_pairs * (p.psi_f * iq ...
    + (p.Ld - p.Lq) * id * iq);
torque_load = load_torque_fn(t, x);
domega_m = (torque_e - torque_load - p.Bm * omega_m) / p.Jm;
dtheta_e = omega_e;
dx = [did; diq; domega_m; dtheta_e];

if nargout > 1
    aux.ud = ud;
    aux.uq = uq;
    aux.vdc = vdc;
    aux.omega_e = omega_e;
    aux.torque_e = torque_e;
    aux.torque_load = torque_load;
    aux.inverter = inverter;
    aux.p_electrical = 1.5 * (ud * id + uq * iq);
    aux.p_copper = 1.5 * p.Rs * (id^2 + iq^2);
    aux.p_mechanical = torque_e * omega_m;
    aux.dE_magnetic = 1.5 * (p.Ld * id * did + p.Lq * iq * diq);
    aux.electromagnetic_balance_residual = aux.p_electrical ...
        - aux.p_copper - aux.p_mechanical - aux.dE_magnetic;
end
end

