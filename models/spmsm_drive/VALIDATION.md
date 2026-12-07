# SPMSM-drive validation record

- Evidence label: `SIMULATED`
- Parameter status: `DEBUG_ONLY_UNVERIFIED`
- MATLAB command: `addpath(fullfile(pwd,'tests')); results=run_all_tests();`
- Validation status: PASS on 2026-09-24
- SPMSM-drive tests: 7 passed, 0 failed
- Full project tests: 12 passed, 0 failed
- MATLAB Code Analyzer: 0 issues in 11 checked files

## Model content

- averaged inverter with a DC-bus-dependent SVPWM voltage-vector limit;
- SPMSM dq current dynamics;
- electromagnetic torque including reluctance torque term;
- mechanical speed and electrical-angle dynamics;
- electromagnetic power-balance diagnostic.

No switching waveform, dead time, iron loss, saturation, or temperature dependence is claimed at this stage.

## Passed tests

1. zero-state equilibrium;
2. positive q-axis current derivative under positive q-axis voltage;
3. SPMSM torque identity when `Ld = Lq`;
4. back-EMF equilibrium at constant speed;
5. preservation of voltage-vector direction during DC-bus saturation;
6. instantaneous electromagnetic energy balance;
7. finite voltage-step simulation with positive acceleration.

These tests validate equation consistency only. The parameter values remain debug-only and are not validated physical evidence.
