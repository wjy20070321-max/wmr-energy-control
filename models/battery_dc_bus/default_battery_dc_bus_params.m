function p = default_battery_dc_bus_params()
%DEFAULT_BATTERY_DC_BUS_PARAMS Debug-only parameters for equation tests.
% Declared simulation values. They are not claimed as measured or calibrated
% hardware parameters; the formal protocol varies them over the registered
% sensitivity ranges.

p.evidence_label = "SIMULATED";
p.parameter_status = "SIMULATED_DECLARED_V1";

p.Q_Ah = 20.0;
p.R0 = 0.08;
p.R1 = 0.03;
p.C1 = 2000.0;
p.Cdc = 0.02;

p.ocv_min = 42.0;
p.ocv_max = 52.8;

p.soc0 = 0.80;
p.vp0 = 0.0;
p.vdc_floor = 1.0;
p.vdc0 = battery_ocv(p.soc0, p);
end
