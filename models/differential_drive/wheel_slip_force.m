function [force_x, slip_ratio, info] = wheel_slip_force( ...
    wheel_speed, wheel_velocity, adhesion, normal_load, p)
%WHEEL_SLIP_FORCE Saturated longitudinal force from a regularized slip law.

denominator = max([abs(wheel_velocity), abs(p.wheel_radius * wheel_speed), ...
    p.slip_velocity_floor]);
slip_ratio = (p.wheel_radius * wheel_speed - wheel_velocity) / denominator;

if isfield(p, 'slip_law') && p.slip_law == "ood_cubic_saturation"
    % Structural OOD law used only by S7: bounded cubic response before
    % adhesion saturation, unlike the tuned linear main law.
    raw_force = p.slip_stiffness * slip_ratio .* (1.0 - 0.35 * slip_ratio.^2);
else
    raw_force = p.slip_stiffness * slip_ratio;
end
force_limit = max(0.0, adhesion) * normal_load;
force_x = min(max(raw_force, -force_limit), force_limit);

info.raw_force = raw_force;
info.force_limit = force_limit;
info.saturated = abs(raw_force) > force_limit && force_limit > 0.0;
info.slip_power = force_x * (p.wheel_radius * wheel_speed - wheel_velocity);
end
