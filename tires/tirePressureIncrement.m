function dpi = tirePressureIncrement(tp)
%TIREPRESSUREINCREMENT MF 6.1 normalised inflation-pressure increment (8 Nov 2026).
% CONTRACT  dpi = tirePressureIncrement(tp)    dpi = (p - p0) / p0  [-]
%   tp.pressure_kPa (setup: the HOT running pressure) and tp.pressureNominal_kPa (the pressure the MF parameters
%   describe); 0 when either is absent (MF 5.2 behaviour). Errors on a non-positive pressure.
% Source: Besselink, Schmeitz & Pacejka 2010 (VSD 48 suppl.) / Pacejka 2012 sec 4.3.2, dpi = (p_i - p_i0) / p_i0.
dpi = 0;
if ~(isfield(tp, 'pressure_kPa') && isfield(tp, 'pressureNominal_kPa')), return; end
p = tp.pressure_kPa; p0 = tp.pressureNominal_kPa;
if ~(isscalar(p) && isscalar(p0) && p > 0 && p0 > 0)
    error('tirePressureIncrement:bad', 'Tyre pressures must be positive scalars [kPa] (got %s / %s).', mat2str(p), mat2str(p0));
end
dpi = (p - p0) / p0;
end
