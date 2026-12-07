function [dx, aux] = differential_drive_slip_dynamics( ...
    t, x, torque_fn, adhesion_fn, disturbance_fn, p)
%DIFFERENTIAL_DRIVE_SLIP_DYNAMICS Differential-drive chassis with wheel slip.
%
% States:
%   [X; Y; psi; v; yaw_rate; omega_L; omega_R]

if numel(x) ~= 7
    error('drive:StateSize', 'State vector must contain seven states.');
end

pose = x(1:3);
v = x(4);
yaw_rate = x(5);
omega_l = x(6);
omega_r = x(7);

torque = torque_fn(t, x);
adhesion = adhesion_fn(t, x);
disturbance = disturbance_fn(t, x);
if numel(torque) ~= 2 || numel(adhesion) ~= 2 || numel(disturbance) ~= 2
    error('drive:InputSize', 'Torque, adhesion, and disturbance vectors must have two elements.');
end
torque = torque(:);
adhesion = adhesion(:);
disturbance = disturbance(:);

half_track = 0.5 * p.track_width;
v_l = v - half_track * yaw_rate;
v_r = v + half_track * yaw_rate;
normal_load = 0.5 * p.mass * p.gravity;

[force_l, slip_l, info_l] = wheel_slip_force( ...
    omega_l, v_l, adhesion(1), normal_load, p);
[force_r, slip_r, info_r] = wheel_slip_force( ...
    omega_r, v_r, adhesion(2), normal_load, p);

rolling_force = p.rolling_resistance * p.mass * p.gravity * sign_with_deadband(v);
drag_force = p.drag_coefficient * v * abs(v);

dv = (force_l + force_r - rolling_force - drag_force + disturbance(1)) / p.mass;
dyaw_rate = (half_track * (force_r - force_l) ...
    - p.yaw_damping * yaw_rate + disturbance(2)) / p.yaw_inertia;
domega_l = (torque(1) - p.wheel_radius * force_l ...
    - p.wheel_damping * omega_l) / p.wheel_inertia;
domega_r = (torque(2) - p.wheel_radius * force_r ...
    - p.wheel_damping * omega_r) / p.wheel_inertia;

dx = [v * cos(pose(3)); ...
      v * sin(pose(3)); ...
      yaw_rate; ...
      dv; ...
      dyaw_rate; ...
      domega_l; ...
      domega_r];

if nargout > 1
    aux.v_l = v_l;
    aux.v_r = v_r;
    aux.force_l = force_l;
    aux.force_r = force_r;
    aux.slip_l = slip_l;
    aux.slip_r = slip_r;
    aux.adhesion_l = adhesion(1);
    aux.adhesion_r = adhesion(2);
    aux.torque_l = torque(1);
    aux.torque_r = torque(2);
    aux.p_drive = torque(1) * omega_l + torque(2) * omega_r;
    aux.p_slip = info_l.slip_power + info_r.slip_power;
    aux.p_roll = max(0.0, rolling_force * v);
    aux.p_drag = max(0.0, drag_force * v);
    aux.p_wheel_damping = p.wheel_damping * (omega_l^2 + omega_r^2);
    aux.p_yaw_damping = p.yaw_damping * yaw_rate^2;
    aux.energy_derivative = p.mass * v * dv ...
        + p.yaw_inertia * yaw_rate * dyaw_rate ...
        + p.wheel_inertia * (omega_l * domega_l + omega_r * domega_r);
    aux.energy_balance_residual = aux.p_drive - aux.energy_derivative ...
        - aux.p_slip - aux.p_roll - aux.p_drag ...
        - aux.p_wheel_damping - aux.p_yaw_damping ...
        + disturbance(1) * v + disturbance(2) * yaw_rate;
end
end

function value = sign_with_deadband(input_value)
if abs(input_value) < 1e-9
    value = 0.0;
else
    value = sign(input_value);
end
end
