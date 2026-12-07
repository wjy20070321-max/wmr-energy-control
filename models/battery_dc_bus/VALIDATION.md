# Battery/DC-bus validation record

- Date: 2026-09-24
- Evidence label: `SIMULATED`
- Parameter status: `DEBUG_ONLY_UNVERIFIED`
- MATLAB command: `addpath(fullfile(pwd,'tests')); results=run_all_tests();`
- Result: 5 passed, 0 failed, MATLAB exit code 0

## Implemented equations

With state `x = [SOC, v_p, V_dc]` and positive current denoting discharge:

```text
i_b      = (OCV(SOC) - v_p - V_dc) / R0
dSOC/dt  = -i_b / (3600 Q_Ah)
dv_p/dt  = -v_p/(R1 C1) + i_b/C1
dV_dc/dt = (i_b - i_load)/C_dc
```

The instantaneous energy diagnostic checks:

```text
OCV*i_b = V_dc*i_load + R0*i_b^2 + v_p^2/R1
          + d(0.5*C1*v_p^2)/dt + d(0.5*C_dc*V_dc^2)/dt
```

## Passed tests

1. no-load equilibrium;
2. initial DC-link discharge under a positive load step;
3. SOC reduction and finite bus voltage under sustained load;
4. instantaneous energy-balance residual;
5. rejection of a non-increasing time vector.

## Limitations

The OCV-SOC relation and all default numeric values are placeholders for equation testing. This record is not physical evidence for a physical battery. Formal runs are blocked until the corresponding parameter-registry rows are linked to verified literature or declared design choices with sensitivity ranges.
