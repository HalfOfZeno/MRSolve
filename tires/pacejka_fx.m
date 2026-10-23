function [Fx, D] = pacejka_fx(kappa_pct, Fz, tp)
%PACEJKA_FX Magic-Formula longitudinal tire force.
%   NOTE: the quasi-steady solver only needs PEAK forces (tires/
%   tire_peak_forces.m, which also applies static camber); this full
%   slip curve is not called by the lap simulation -- it is kept for
%   slip-curve plots and a future transient/slip-based model.
%   [Fx, D] = pacejka_fx(kappa_pct, Fz, tp)
%   kappa_pct : longitudinal slip ratio [%], any size
%   Fz        : vertical load [N]
%   tp        : tire parameter struct, see tire_params_default.m
%
%   D is the peak longitudinal force (load-sensitive friction * Fz).

Fz = max(Fz, 0);
if isfield(tp, 'model') && strcmp(tp.model, 'mf52')
    [Fx, ~, ~, dd] = tireForces(0, kappa_pct/100, Fz, 0, tp); D = dd.mux .* Fz; return
end
[~, mux] = tire_mu(Fz, tp);
D   = mux .* Fz;

Bx = tp.Bx .* kappa_pct;
Fx = D .* sin(tp.Cx .* atan(Bx - tp.Ex .* (Bx - atan(Bx))));

end
