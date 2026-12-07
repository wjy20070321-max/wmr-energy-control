function p = default_spmsm_drive_params()
%DEFAULT_SPMSM_DRIVE_PARAMS Debug-only SPMSM and inverter parameters.
% Declared simulation values. They are representative model parameters, not
% measured hardware data; sensitivity ranges are registered separately.

p.evidence_label = "SIMULATED";
p.parameter_status = "SIMULATED_DECLARED_V1";

p.pole_pairs = 4;
p.Rs = 0.35;
p.Ld = 1.5e-3;
p.Lq = 1.5e-3;
p.psi_f = 0.08;
p.Jm = 2.0e-3;
p.Bm = 2.0e-4;
p.current_limit = 30.0;

p.voltage_utilization = 1.0 / sqrt(3.0);
p.vdc_nominal = 48.0;

p.id0 = 0.0;
p.iq0 = 0.0;
p.omega_m0 = 0.0;
p.theta_e0 = 0.0;
end
