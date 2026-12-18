function c = aeroFloorRules(fl, car, hF_mm, hR_mm)
%AEROFLOORRULES FS 2027 v1.0 checks of an aeroFloor undertray at the static floor heights (21 Nov 2026).
%   c = aeroFloorRules(fl, car, hF_mm, hR_mm)   -> .pass, .fails (cellstr), .rows (table: rule, value, limit, margin, ok)
% Rules (text of FS_Rules_2027_v1.0):
%   T 2.2.1  static ground clearance of any part other than the tyres >= 30 mm (the floor's lowest point, driver aboard)
%   T 2.2.2  no skirts / devices touching the track: fences end at the floor line (>= 30 mm static), not modelled lower
%   T 2.1.4  nothing ahead of the front-tyre leading edge may enter the 75 mm x 250 mm cuboids on the ground: the floor
%            leading edge is kept behind X = -R (front tyre leading edge)
%   T 2.1.3  keep-out 75 mm ahead of / behind each tyre, outboard of the tyre's inboard plane: the floor half-width
%            stays inside the inboard planes over X = axle -+ (R + 75); the outer extension only between the zones
%   T 8.2.2  devices lower than the tyre tops, behind the front-tyre leading edge: not wider than the wheels' outer faces
%   T 8.2.3  not further rearward than 250 mm behind the rearmost tyre point
%   T 8.2.1  ahead of the front-tyre leading edge < 350 mm; between: below the tyre tops (diffuser end roof)
g = car.geometry; R = 0.2615; if isfield(car, 'tires') && isfield(car.tires, 'unloadedDiameter_mm'), R = car.tires.unloadedDiameter_mm / 2000; end
W = g.tireSectionWidth_m; WB = g.wheelbase_m; d = fl.design;
yInF = g.trackFront_m / 2 - W / 2; yInR = g.trackRear_m / 2 - W / 2; yOut = max(g.trackFront_m, g.trackRear_m) / 2 + W / 2;
x = linspace(fl.x_le, d.x_e, 400)';
hl = (hF_mm + (hR_mm - hF_mm) * x / WB);
kick = 1000 * fl.inletKick_m * max(0, 1 - (x - fl.x_le) / max(fl.inletL_m, 1e-6)).^2;
roof = zeros(size(x));
for iz = 1:numel(fl.zones), zn = fl.zones(iz); r = interp1(zn.roof_x(:), zn.roof_dz(:), x, 'linear', 0); r(x < zn.roof_x(1)) = 0; roof = max(roof, 1000 * r); end
hmin = min(hl + kick);
rows = {};
rows(end + 1, :) = {'T 2.2.1 floor lowest point, mm', hmin, 30, hmin - 30};
rows(end + 1, :) = {'T 2.1.4 floor leading edge X behind the front-tyre LE, mm', 1000 * fl.x_le, -1000 * R, 1000 * (fl.x_le + R)};
rows(end + 1, :) = {'T 2.1.3 half-width in the front keep-out band, mm', 1000 * min(d.b_m, 1e9), 1000 * yInF, 1000 * (yInF - d.b_m)};
rows(end + 1, :) = {'T 2.1.3 half-width in the rear keep-out band, mm', 1000 * d.b_m, 1000 * yInR, 1000 * (yInR - d.b_m)};
rows(end + 1, :) = {'T 8.2.2 widest point (incl. outer extension), mm', 1000 * (d.b_m + d.outerExtra_m), 1000 * yOut, 1000 * (yOut - d.b_m - d.outerExtra_m)};
xr = WB + R + 0.25;
rows(end + 1, :) = {'T 8.2.3 diffuser end X, mm', 1000 * d.x_e, 1000 * xr, 1000 * (xr - d.x_e)};
zEnd = hl(end) + roof(end);
rows(end + 1, :) = {'T 8.2.1 diffuser end roof Z below the tyre top, mm', zEnd, 2000 * R, 2000 * R - zEnd};
if d.outerExtra_m > 0
    rows(end + 1, :) = {'T 2.1.3 outer extension X range inside the free band, mm', 1000 * (fl.outer.x1 - fl.outer.x0), 1000 * ((WB - R - 0.075) - (R + 0.075)), ...
        1000 * (min(fl.outer.x0 - (R + 0.075), (WB - R - 0.075) - fl.outer.x1))};
end
T = cell2table(rows, 'VariableNames', {'rule', 'value', 'limit', 'margin'}); T.ok = T.margin >= -1e-9;
c = struct('rows', T, 'pass', all(T.ok), 'fails', {T.rule(~T.ok)'});
end
