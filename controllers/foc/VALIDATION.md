# FOC validation record

- Evidence label: `SIMULATED`
- Parameter status: `DEBUG_ONLY_UNVERIFIED`
- MATLAB command: `addpath(fullfile(pwd,'tests')); results=run_all_tests();`
- Validation status: PASS on 2026-09-24
- FOC tests: 7 passed, 0 failed
- Full project tests: 19 passed, 0 failed
- MATLAB Code Analyzer: 0 issues in 16 checked files

## Implemented behavior

- discrete id/iq PI control;
- motor-parameter-based gain initialization;
- dq cross-coupling and back-EMF feedforward;
- vector current-reference limiting;
- DC-bus-dependent voltage saturation;
- back-calculation anti-windup and integrator magnitude guard;
- fixed-step RK4 plant propagation for closed-loop debugging.

This controller is the inner electrical layer. It is not the paper's proposed outer robust NMPC and does not constitute a formal experimental result.

## Passed tests

1. zero-error equilibrium at standstill;
2. positive q-axis voltage command for a positive q-axis current error;
3. back-EMF feedforward at nonzero speed;
4. current-reference and DC-bus voltage-vector limits;
5. anti-windup reduction of integrator growth under sustained saturation;
6. closed-loop q-axis current tracking with near-zero d-axis current;
7. voltage-saturation activation after a simulated bus sag.

The first test run exposed an invalid MATLAB assignment to a transposed matrix slice in the logging code. The controller equations had already passed their direct tests. The logger was corrected to receive the voltage command in a temporary vector, after which the complete suite passed.
