function [dx, aux] = battery_dc_bus_dynamics(t, x, i_load_fn, p)
%BATTERY_DC_BUS_DYNAMICS First-order Thevenin battery and DC-link ODE.
%
% States:
%   x(1) = state of charge, dimensionless
%   x(2) = polarization voltage, V
%   x(3) = DC-link voltage, V
%
% Positive current denotes battery discharge into the DC link.

if numel(x) ~= 3
    error('battery_dc_bus:StateSize', 'State vector must contain [soc; vp; vdc].');
end

soc = x(1);
vp = x(2);
vdc = x(3);

i_load = i_load_fn(t, x);
voc = battery_ocv(soc, p);
i_b = (voc - vp - vdc) / p.R0;

dsoc = -i_b / (3600.0 * p.Q_Ah);
dvp = -vp / (p.R1 * p.C1) + i_b / p.C1;
dvdc = (i_b - i_load) / p.Cdc;
dx = [dsoc; dvp; dvdc];

if nargout > 1
    aux.voc = voc;
    aux.i_b = i_b;
    aux.i_load = i_load;
    aux.p_chemical = voc * i_b;
    aux.p_load = vdc * i_load;
    aux.p_r0_loss = p.R0 * i_b^2;
    aux.p_r1_loss = vp^2 / p.R1;
    aux.dE_polarization = vp * p.C1 * dvp;
    aux.dE_dc_link = vdc * p.Cdc * dvdc;
    aux.energy_balance_residual = aux.p_chemical - aux.p_load ...
        - aux.p_r0_loss - aux.p_r1_loss ...
        - aux.dE_polarization - aux.dE_dc_link;
end
end

