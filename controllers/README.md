# Controller implementation status

All controller outputs are used only in `SIMULATED` studies.

Implemented:

- discrete dq-current FOC PI controller;
- cross-coupling and back-EMF feedforward;
- current-reference magnitude limiting;
- DC-bus-dependent voltage-vector saturation;
- back-calculation anti-windup;
- fixed-step closed-loop FOC/SPMSM simulation for debugging.

Pending:

- wheel-speed PI and geometric controller B0;
- kinematic MPC B1;
- electromechanical NMPC variants B2-B4;
- proposed robust controller P.

