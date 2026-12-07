function c = default_foc_params(motor_p)
%DEFAULT_FOC_PARAMS Debug-only discrete current-controller parameters.
% PI gains use pole-zero cancellation for the first-order dq current plant.

c.evidence_label = "SIMULATED";
c.parameter_status = "SIMULATED_DECLARED_V1";

c.Ts = 1.0e-4;
c.current_bandwidth_hz = 300.0;
c.antiwindup_bandwidth_hz = 100.0;

omega_c = 2.0 * pi * c.current_bandwidth_hz;
c.Kp = [motor_p.Ld; motor_p.Lq] * omega_c;
c.Ki = [motor_p.Rs; motor_p.Rs] * omega_c;
c.Kaw = 2.0 * pi * c.antiwindup_bandwidth_hz;

c.current_limit = motor_p.current_limit;
c.integrator_voltage_limit = 2.0 * motor_p.voltage_utilization ...
    * motor_p.vdc_nominal;
end
