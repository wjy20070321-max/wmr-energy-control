# Differential-drive and wheel-slip validation record

- Evidence label: `SIMULATED`
- Parameter status: `DEBUG_ONLY_UNVERIFIED`
- MATLAB command: `addpath(fullfile(pwd,'tests')); results=run_all_tests();`
- Validation status: PASS on 2026-09-24
- Differential-drive tests: 6 passed, 0 failed
- Full project tests: 25 passed, 0 failed
- MATLAB Code Analyzer: 0 issues in 20 checked files

## Model content

- planar differential-drive pose and yaw dynamics;
- independent left/right wheel rotational dynamics;
- regularized longitudinal slip ratio;
- adhesion-dependent saturated tire force;
- rolling resistance, aerodynamic drag, wheel damping, and yaw damping;
- mechanical and slip-power accounting.

The main slip law is intentionally transparent and low-dimensional. An alternative law will be added later for S7 OOD testing; this debug model is not claimed to reproduce a particular tire or terrain measurement.

## Passed tests

1. zero-state equilibrium;
2. equal-torque straight motion;
3. opposite-torque yaw motion;
4. low-adhesion force saturation and positive slip loss;
5. mechanical energy balance including external disturbance power;
6. finite simulation with time-varying adhesion and finite slip outputs.

The first run exposed a sign error in the external-disturbance power term of the energy ledger. The force and motion equations were retained; only the audit sign was corrected, after which the complete suite passed.
