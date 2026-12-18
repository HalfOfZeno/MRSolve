function [fl, sh] = aeroFloorShape(fl, hF_mm, hR_mm, ns)
%AEROFLOORSHAPE Edge-leakage factors of a floor from the ground-image vortex lattice (21 Nov 2026).
%
%   [fl, sh] = aeroFloorShape(fl, hF_mm, hR_mm)    at the static floor heights (default 35 / 45)
% The floor is lattice-modelled as one rectangular plate of span 2 b with the width-weighted mean roof of its zones
% (aeroVlmGround). Two numbers are taken from it and written into every zone of fl:
%   kSpan = (lift of the plate) / (2 b x centre-strip sectional lift)  - the mean / centre spanwise load ratio that the
%           centre-line 1-D channel of aeroFloor is multiplied by (edge leakage)
%   dxcp  = x_cp(lattice) - x_cp(1-D channel)  - the chordwise shift of the centre of pressure that leakage causes
%           (the flat floor's suction bleeds out of the open sides; the diffuser keeps it)
% sh: struct of the lattice result and the two factors.
if nargin < 2 || isempty(hF_mm), hF_mm = 35; end
if nargin < 3 || isempty(hR_mm), hR_mm = 45; end
if nargin < 4 || isempty(ns), ns = 16; end
d = fl.design; WB = fl.WB_m; dx = 0.025;
x = (fl.x_le:dx:d.x_e)'; if x(end) < d.x_e - 1e-9, x(end + 1) = d.x_e; end
hl = (hF_mm + (hR_mm - hF_mm) * x / WB) / 1000;
rise = zeros(size(x)); wsum = 0;
for iz = 1:numel(fl.zones)
    zn = fl.zones(iz); r = interp1(zn.roof_x(:), zn.roof_dz(:), x, 'linear', 0); r(x < zn.roof_x(1)) = 0;
    rise = rise + zn.halfWidth_m * r; wsum = wsum + zn.halfWidth_m;
end
kick = getfield_or(fl, 'inletKick_m', 0) * max(0, 1 - (x - fl.x_le) / max(getfield_or(fl, 'inletL_m', 0.15), 1e-6)).^2;
z = hl + rise / wsum + kick;
R = aeroVlmGround(x, z, 2 * d.b_m, ns);
[~, j] = sort(abs(R.ys)); c = mean(R.strip(j(1:2)));
kSpan = R.ClA / (2 * d.b_m * c);
for iz = 1:numel(fl.zones), fl.zones(iz).kSpan = kSpan; fl.zones(iz).dxcp = 0; end
[~, ~, x1d] = aeroFloor(fl, hF_mm, hR_mm);
dxcp = R.xcp - x1d;
for iz = 1:numel(fl.zones), fl.zones(iz).dxcp = dxcp; end
sh = struct('vlm', R, 'kSpan', kSpan, 'dxcp', dxcp, 'xcpVlm', R.xcp, 'xcp1D', x1d, 'ClAvlm', -R.ClA, 'hF_mm', hF_mm, 'hR_mm', hR_mm);
end
