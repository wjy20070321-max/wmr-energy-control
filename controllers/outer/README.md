# Outer trajectory controllers

The outer layer is evaluated entirely in the `SIMULATED` coupled plant. B0 is a geometric plus wheel-speed PI baseline. B1 is a kinematic predictive baseline. B2-B4 and P use the same electromechanical predictive interface with progressively richer objective terms and robust tightening.
