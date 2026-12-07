# Unified coupled-plant validation record

- Evidence label: `SIMULATED`
- Parameter status: `DEBUG_ONLY_UNVERIFIED`
- Validation status: PASS on 2026-09-24
- Unified coupled-plant tests: 4 passed, 0 failed
- Full project tests: 29 passed, 0 failed

The unified plant uses a 16-state vector containing battery/DC-link states, two PMSM electrical states and electrical angles, and differential-drive chassis/wheel states. FOC voltage commands are held over each electrical step; inverter power is reflected into the DC bus using explicitly declared efficiency parameters.

The outer-loop development runner adds B0-B4/P controllers and S1-S7 scenario functions. Development results are stored under `05_data/raw` and remain labelled `SIMULATED`; they are not literature-verified physical evidence.
