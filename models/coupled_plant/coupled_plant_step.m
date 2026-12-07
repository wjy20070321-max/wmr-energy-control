function [x_next, controller_state_next, aux] = coupled_plant_step( ...
    t, x, controller_state, torque_ref, adhesion_fn, disturbance_fn, p)
%COUPLED_PLANT_STEP One held-input multirate plant step.

layout = coupled_plant_state_layout();
torque_ref = torque_ref(:);
if numel(torque_ref) ~= 2
    error('coupled:TorqueReferenceSize', 'torque_ref must contain [TL; TR].');
end

iq_gain = 1.5 * p.motor.pole_pairs * p.motor.psi_f;
current_ref = [0.0; torque_ref(1) / iq_gain; 0.0; torque_ref(2) / iq_gain];
current_meas_l = x([layout.id_l; layout.iq_l]);
current_meas_r = x([layout.id_r; layout.iq_r]);

[u_l, state_l, info_l] = foc_current_controller_step( ...
    current_ref(1:2), current_meas_l, x(layout.omega_l), x(layout.vdc), ...
    p.motor, p.current_loop, controller_state.left);
[u_r, state_r, info_r] = foc_current_controller_step( ...
    current_ref(3:4), current_meas_r, x(layout.omega_r), x(layout.vdc), ...
    p.motor, p.current_loop, controller_state.right);

f = @(time, state) coupled_plant_rhs(time, state, u_l, u_r, ...
    adhesion_fn, disturbance_fn, p);
h = p.Ts;
k1 = f(t, x);
k2 = f(t + 0.5 * h, x + 0.5 * h * k1);
k3 = f(t + 0.5 * h, x + 0.5 * h * k2);
k4 = f(t + h, x + h * k3);
x_next = x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

controller_state_next.left = state_l;
controller_state_next.right = state_r;
[~, aux] = f(t, x);
aux.torque_ref = torque_ref;
aux.current_ref = current_ref;
aux.u_dq_left = u_l;
aux.u_dq_right = u_r;
aux.left_controller = info_l;
aux.right_controller = info_r;
aux.energy_label = "SIMULATED";
end
