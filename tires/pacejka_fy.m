function [Fy, D] = pacejka_fy(alpha_deg, Fz, tp)
%PACEJKA_FY Magic-Formula lateral tire force.
%   NOTE: the quasi-steady solver only needs PEAK forces (tires/
%   tire_peak_forces.m, which also applies static camber); this full
%   slip curve is not called by the lap simulation -- it is kept for
%   slip-curve plots and a future transient/slip-based model.
%   [Fy, D] = pacejka_fy(alpha_deg, Fz, tp)
%   alpha_deg : slip angle [deg], any size
%   Fz        : vertical load [N], same size as alpha_deg or scalar
%   tp        : tire parameter struct, see tire_params_default.m
%
%   D is the peak lateral force (load-sensitive friction * Fz), i.e. the
%   value used directly for GGV construction (peak grip), returned so
%   callers don't need to re-derive it.

Fz = max(Fz, 0);
if isfield(tp, 'model') && strcmp(tp.model, 'mf52')
    [~, Fy, ~, dd] = tireForces(alpha_deg, 0, Fz, 0, tp); D = dd.muy .* Fz; return
end
[muy, ~] = tire_mu(Fz, tp);
D   = muy .* Fz;                    % peak force [N]

Bx = tp.By .* alpha_deg;
Fy = D .* sin(tp.Cy .* atan(Bx - tp.Ey .* (Bx - atan(Bx))));

end
