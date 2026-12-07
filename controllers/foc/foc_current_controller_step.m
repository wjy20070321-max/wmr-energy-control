function [u_dq, state_next, info] = foc_current_controller_step( ...
    i_ref, i_meas, omega_m, vdc, motor_p, ctrl_p, state)
%FOC_CURRENT_CONTROLLER_STEP One discrete dq-current FOC update.

if numel(i_ref) ~= 2 || numel(i_meas) ~= 2
    error('foc:CurrentVectorSize', 'Current references and measurements must be two-element vectors.');
end
if ~isfield(state, 'integrator') || numel(state.integrator) ~= 2
    error('foc:ControllerState', 'Controller state must contain a two-element integrator.');
end

i_ref_requested = i_ref(:);
i_meas = i_meas(:);
[i_ref_limited, current_limit_scale] = limit_vector_norm( ...
    i_ref_requested, ctrl_p.current_limit);
current_error = i_ref_limited - i_meas;

omega_e = motor_p.pole_pairs * omega_m;
u_feedforward = [ ...
    -omega_e * motor_p.Lq * i_meas(2); ...
    omega_e * (motor_p.Ld * i_meas(1) + motor_p.psi_f)];
u_pi = ctrl_p.Kp .* current_error + state.integrator(:);
u_unsaturated = u_pi + u_feedforward;

[u_dq, inverter] = average_inverter_dq(u_unsaturated, vdc, motor_p);
antiwindup_correction = ctrl_p.Kaw * (u_dq - u_unsaturated);
integrator_candidate = state.integrator(:) + ctrl_p.Ts * ( ...
    ctrl_p.Ki .* current_error + antiwindup_correction);
[integrator_next, integrator_limit_scale] = limit_vector_norm( ...
    integrator_candidate, ctrl_p.integrator_voltage_limit);

state_next.integrator = integrator_next;
state_next.step_count = state.step_count + uint64(1);

info.i_ref_requested = i_ref_requested;
info.i_ref_limited = i_ref_limited;
info.current_reference_scale = current_limit_scale;
info.current_reference_limited = current_limit_scale < 1.0;
info.current_error = current_error;
info.u_feedforward = u_feedforward;
info.u_pi = u_pi;
info.u_unsaturated = u_unsaturated;
info.inverter = inverter;
info.antiwindup_correction = antiwindup_correction;
info.integrator_limited = integrator_limit_scale < 1.0;
end

function [limited, scale] = limit_vector_norm(vector, magnitude_limit)
if ~isscalar(magnitude_limit) || ~isfinite(magnitude_limit) || magnitude_limit < 0.0
    error('foc:InvalidMagnitudeLimit', 'Magnitude limit must be a finite nonnegative scalar.');
end

vector = vector(:);
vector_norm = norm(vector, 2);
if vector_norm > magnitude_limit && vector_norm > 0.0
    scale = magnitude_limit / vector_norm;
else
    scale = 1.0;
end
limited = scale * vector;
end

