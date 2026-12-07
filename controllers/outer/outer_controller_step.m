function [torque_ref, state_next, info] = outer_controller_step(controller_id, t, x, ref, state, p, scenario)
%OUTER_CONTROLLER_STEP Unified B0-B4/P outer-loop interface.
layout = coupled_plant_state_layout();
controller_id = upper(string(controller_id));
pose = [x(layout.X); x(layout.Y); x(layout.psi)];
v = x(layout.v);
yaw_rate = x(layout.yaw_rate);
omega = x([layout.omega_l; layout.omega_r]);
vdc = x(layout.vdc);
mu = scenario.adhesion_fn(t, x);
dx = ref.X - pose(1);
dy = ref.Y - pose(2);
e_long = cos(pose(3)) * dx + sin(pose(3)) * dy;
e_lat = -sin(pose(3)) * dx + cos(pose(3)) * dy;
e_psi = atan2(sin(ref.psi - pose(3)), cos(ref.psi - pose(3)));
info = struct();
info.solver_iterations = 0;
switch controller_id
    case "B0"
        [v_cmd, w_cmd] = geometric_command(e_long, e_lat, e_psi, ref, p);
        [torque_ref, state_next] = wheel_pi_command(v_cmd, w_cmd, omega, state, p);
        objective = "tracking_only_classical";
    case "B1"
        [torque_ref, state_next] = kinematic_predictive_command(e_long, e_lat, e_psi, ref, omega, vdc, state, p);
        objective = "kinematic_tracking";
    otherwise
        use_energy = any(controller_id == ["B3", "P"]);
        use_slip = any(controller_id == ["B4", "P"]);
        robust = controller_id == "P";
        [torque_ref, state_next, objective, solve_status, solver_iterations] = electromechanical_predictive_command(...
            e_long, e_lat, e_psi, ref, v, yaw_rate, omega, vdc, mu, state, p, use_energy, use_slip, robust);
        state_next.solve_count = state.solve_count + 1;
        info.solve_status = solve_status;
        info.solver_iterations = solver_iterations;
end
state_next.controller_id = controller_id;
state_next.last_torque = torque_ref;
if isfield(info, 'solve_status') && info.solve_status == "fallback"
    state_next.fallback_count = state.fallback_count + 1;
end
info.controller_id = controller_id;
info.e_long = e_long;
info.e_lat = e_lat;
info.e_psi = e_psi;
info.vdc = vdc;
info.mu = mu(:);
info.objective = objective;
info.evidence_label = "SIMULATED";
end

function [v_cmd, w_cmd] = geometric_command(e_long, e_lat, e_psi, ref, p)
v_cmd = max(0.0, ref.v + p.outer.k_v * e_long);
w_cmd = ref.yaw_rate + p.outer.k_lat * e_lat + p.outer.k_psi * e_psi;
v_cmd = min(v_cmd, p.outer.v_max);
w_cmd = min(max(w_cmd, -p.outer.yaw_rate_max), p.outer.yaw_rate_max);
end

function [tau, next] = wheel_pi_command(v_cmd, w_cmd, omega, state, p)
half_track = 0.5 * p.chassis.track_width;
omega_ref = [v_cmd - half_track * w_cmd; v_cmd + half_track * w_cmd] / p.chassis.wheel_radius;
e = omega_ref - omega;
integral = state.integral_wheel + p.outer.Ts * e;
tau = p.outer.kp_wheel * e + p.outer.ki_wheel * integral;
tau = min(max(tau, -p.outer.torque_limit), p.outer.torque_limit);
next = state;
next.integral_wheel = integral;
next.last_feasible_torque = tau;
end

function [tau, next] = kinematic_predictive_command(e_long, e_lat, e_psi, ref, omega, vdc, state, p)
[v_cmd, w_cmd] = geometric_command(e_long, e_lat, e_psi, ref, p);
half_track = 0.5 * p.chassis.track_width;
omega_target = [v_cmd - half_track * w_cmd; v_cmd + half_track * w_cmd] / p.chassis.wheel_radius;
tau = p.outer.kinematic_gain * (omega_target - omega);
tau = min(max(tau, -p.outer.torque_limit), p.outer.torque_limit);
vdc_limit = p.outer.vdc_torque_scale * max(vdc, p.battery.vdc_floor);
tau = min(max(tau, -vdc_limit), vdc_limit);
next = state;
next.last_feasible_torque = tau;
end

function [tau_best, next, objective, status, iterations] = electromechanical_predictive_command(...
    e_long, e_lat, e_psi, ref, v, yaw_rate, omega, vdc, mu, state, p, use_energy, use_slip, robust)
[v_cmd, w_cmd] = geometric_command(e_long, e_lat, e_psi, ref, p);
half_track = 0.5 * p.chassis.track_width;
omega_ref = [v_cmd - half_track * w_cmd; v_cmd + half_track * w_cmd] / p.chassis.wheel_radius;
tau_nom = p.outer.nmpc_gain * (omega_ref - omega);
tau_nom = min(max(tau_nom, -p.outer.torque_limit), p.outer.torque_limit);
[tau_best, solver_info] = robust_predictive_optimizer(omega, omega_ref, v, yaw_rate, vdc, mu, p, use_energy, use_slip, robust, tau_nom);
status = solver_info.status;
iterations = solver_info.iterations;
next = state;
next.last_feasible_torque = tau_best;
objective = "electromechanical_tracking";
if use_energy, objective = objective + "+energy"; end
if use_slip, objective = objective + "+slip"; end
if robust, objective = objective + "+robust"; end
return
end
