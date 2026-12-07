function [tau, info] = robust_predictive_optimizer(omega, omega_ref, v, yaw_rate, vdc, mu, p, use_energy, use_slip, robust, initial)
%ROBUST_PREDICTIVE_OPTIMIZER Small-horizon projected-gradient NMPC surrogate.
% This is a deterministic numerical optimizer, not an embedded timing claim.
N = p.outer.prediction_horizon;
u = repmat(initial(:), 1, N);
if robust
    tighten = 1.0 - p.outer.robust_tightening * (1.0 + max(0.0, 0.8 - min(mu)));
else
    tighten = 1.0;
end
u_limit = min(p.outer.torque_limit * tighten, p.outer.vdc_torque_scale * max(vdc, p.battery.vdc_floor));
if robust && (vdc < p.outer.vdc_safe_threshold || min(mu) < p.outer.mu_safe_threshold)
    u_limit = 0.75 * u_limit;
end
u = min(max(u, -u_limit), u_limit);
step = 0.08;
delta = 1.0e-3;
status = "optimal_gradient";
for iter = 1:p.outer.optimizer_iterations
    base = local_cost(u, omega, omega_ref, v, yaw_rate, vdc, mu, p, use_energy, use_slip, robust);
    if ~isfinite(base)
        status = "fallback";
        break
    end
    g = zeros(size(u));
    for a = 1:2
        for b = 1:N
            up = u;
            up(a, b) = min(u_limit, up(a, b) + delta);
            g(a, b) = (local_cost(up, omega, omega_ref, v, yaw_rate, vdc, mu, p, use_energy, use_slip, robust) - base) / delta;
        end
    end
    u = min(max(u - step * g, -u_limit), u_limit);
end
tau = u(:, 1);
if any(~isfinite(tau)) || status == "fallback"
    tau = initial(:);
    status = "fallback";
end
info.status = status;
info.iterations = iter;
info.u_limit = u_limit;
info.objective_value = local_cost(u, omega, omega_ref, v, yaw_rate, vdc, mu, p, use_energy, use_slip, robust);
end

function cost = local_cost(u, omega, omega_ref, v, yaw_rate, vdc, mu, p, use_energy, use_slip, robust)
dt = p.outer.Ts;
omega_k = omega(:);
v_k = v;
r_k = yaw_rate;
cost = 0.0;
for k = 1:size(u, 2)
    tau = u(:, k);
    omega_k = omega_k + dt * (tau - p.chassis.wheel_damping * omega_k) / p.chassis.wheel_inertia;
    v_k = v_k + dt * (sum(tau) / max(p.chassis.wheel_radius * p.chassis.mass, 1e-6) - p.chassis.drag_coefficient * v_k * abs(v_k) / p.chassis.mass);
    r_k = r_k + dt * (p.chassis.track_width / (2.0 * p.chassis.yaw_inertia)) * (tau(2) - tau(1));
    cost = cost + p.outer.weight_track * sum((omega_k - omega_ref).^2) + p.outer.weight_effort * sum(tau.^2) + p.outer.weight_speed * (v_k - v)^2 + p.outer.weight_yaw * r_k^2;
    if use_energy
        cost = cost + p.outer.weight_energy * sum(abs(tau .* omega_k)) / max(vdc, p.battery.vdc_floor);
    end
    if use_slip
        slip_proxy = sum(max(0.0, abs(p.chassis.wheel_radius * omega_k - v_k) - p.outer.slip_deadband).^2 ./ max(mu(:), 0.05));
        cost = cost + p.outer.weight_slip * slip_proxy;
    end
    if robust
        cost = cost + p.outer.weight_robust * sum(max(0.0, abs(tau) - p.outer.robust_torque_fraction * p.outer.torque_limit).^2);
    end
end
end
