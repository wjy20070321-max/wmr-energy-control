function [u_dq, info] = average_inverter_dq(u_dq_ref, vdc, p)
%AVERAGE_INVERTER_DQ Apply the linear SVPWM voltage-vector limit.

if numel(u_dq_ref) ~= 2
    error('spmsm_drive:VoltageSize', 'u_dq_ref must contain [ud; uq].');
end
if ~isscalar(vdc) || ~isfinite(vdc) || vdc < 0.0
    error('spmsm_drive:InvalidBusVoltage', 'vdc must be a finite nonnegative scalar.');
end

u_dq_ref = u_dq_ref(:);
u_limit = p.voltage_utilization * vdc;
ref_norm = norm(u_dq_ref, 2);

if ref_norm > u_limit && ref_norm > 0.0
    scale = u_limit / ref_norm;
else
    scale = 1.0;
end
u_dq = scale * u_dq_ref;

info.u_limit = u_limit;
info.reference_norm = ref_norm;
info.applied_norm = norm(u_dq, 2);
info.scale = scale;
info.saturated = scale < 1.0;
end

