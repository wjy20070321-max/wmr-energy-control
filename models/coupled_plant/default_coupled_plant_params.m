function p = default_coupled_plant_params()
%DEFAULT_COUPLED_PLANT_PARAMS Assemble the debug-only multirate plant.

p.evidence_label = "SIMULATED";
p.parameter_status = "SIMULATED_DECLARED_V1";
p.battery = default_battery_dc_bus_params();
p.motor = default_spmsm_drive_params();
p.chassis = default_differential_drive_params();

% The chassis wheel inertia includes the directly coupled motor rotor.
p.chassis.wheel_inertia = p.chassis.wheel_inertia + p.motor.Jm;
p.inverter_efficiency = 0.97;
p.regenerative_efficiency = 0.90;
p.auxiliary_power = 0.0;
p.auxiliary_power_fn = @(~, ~) p.auxiliary_power;
p.current_loop = default_foc_params(p.motor);
p.Ts = p.current_loop.Ts;
p.vdc_floor = p.battery.vdc_floor;
end
