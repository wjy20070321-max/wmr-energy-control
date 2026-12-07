# Model implementation status

All model outputs are `SIMULATED`.

The implemented subsystems are `battery_dc_bus` and `spmsm_drive`. Their default numeric values are explicitly marked `DEBUG_ONLY_UNVERIFIED` and exist only to exercise equations and tests. They are not validated physical parameters and must not be used in confirmatory experiments until the parameter registry contains verified sources.

Planned implementation order:

1. battery and DC bus;
2. averaged inverter and SPMSM dq model (implemented at equation-test level);
3. FOC current loop (next);
4. differential-drive chassis;
5. wheel-ground slip models;
6. coupled multirate plant.
