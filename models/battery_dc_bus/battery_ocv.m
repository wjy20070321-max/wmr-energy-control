function voc = battery_ocv(soc, p)
%BATTERY_OCV Debug OCV-SOC relation for the first-order battery model.
% The relation is deliberately simple so equation tests do not masquerade
% as a validated cell model. Replace it with a sourced map before formal runs.

soc_eval = min(max(soc, 0.0), 1.0);
voc = p.ocv_min + (p.ocv_max - p.ocv_min) .* soc_eval;
end

