function [c, rec] = bodyBuildCar(car0, info0, dz)
%BODYBUILDCAR Shadow helper (21 Nov 2026): the scored MR003A car with a modelled body / cooling / floor.
%   [c, rec] = bodyBuildCar(car0, info0, dz)
%   dz.cool   [] (placeholder: body CdA 0.50 constant, radiator row 7.0 kg) or struct n, W, H, Fd, rin, rex, fan
%   dz.floor  [] (placeholder ut [1.90 0.16 0.45 0.07]) or a design struct for aeroFloorDefaults
%   dz.trace  struct t, V (design lap for the cooling average); dz.kgPerM2 floor areal mass (2.0); dz.areaRef (2.2093)
%   dz.bodyOff true: the body row stays the 0.50 placeholder even with a cooling design (cooling drag only)
% Maps 'full' and 'wings' are rebuilt with aeroMapParts on the rev B wing tables (info0.P); mass rows 'Radiator +
% cooling' and 'Undertray, sidepods, bodywork' follow the designs.
P = info0.P; c = car0; rec = struct();
mc = c.mass.components; nm = {mc.name};
kR = find(strncmp(nm, 'Radiator', 8)); kB = find(strncmp(nm, 'Undertray', 9));
bodyC = []; 
if ~isempty(getfield_or(dz, 'cool', []))
    q = dz.cool; cd = aeroCoolingDefaults(struct('core', struct('W', q.W, 'H', q.H, 'Fd', q.Fd)));
    cd.Ain_m2 = q.rin * q.W * q.H; cd.Aex_m2 = q.rex * q.W * q.H;
    if getfield_or(q, 'fan', false), cd.fan.dp0_Pa = 250; cd.mFixed_kg = cd.mFixed_kg + 1.0; end
    d = aeroCoolingDesign(cd, q.n, dz.trace.t, dz.trace.V);
    bp = aeroBodyDefaults(c);
    bp.pods(1).A_front_m2 = max(bp.pods(1).A_front_m2, d.podFront_m2); bp.pods(1).A_inlet_m2 = cd.Ain_m2;
    if q.n == 2, bp.pods(2).A_front_m2 = max(bp.pods(2).A_front_m2, d.podFront_m2); bp.pods(2).A_inlet_m2 = cd.Ain_m2; end
    B = aeroBodyDrag(c, bp);
    if getfield_or(dz, 'bodyOff', false), bodyC = struct('CdA', 0.50 + d.CdA_m2, 'z_m', (0.50 * 0.35 + d.CdA_m2 * 0.22) / (0.50 + d.CdA_m2));
    else, bodyC = struct('CdA', B.CdA + d.CdA_m2, 'z_m', (B.CdA * B.z_m + d.CdA_m2 * 0.22) / (B.CdA + d.CdA_m2)); end
    P.body = bodyC;
    mc(kR).mass_kg = d.mRow_kg; if q.n == 2, mc(kR).y_mm = 0; end
    rec.cool = d; rec.body = B;
end
if ~isempty(getfield_or(dz, 'floor', []))
    fl = aeroFloorDefaults(dz.floor); [fl, sh] = aeroFloorShape(fl);
    P.ut = fl; rec.floor = fl; rec.shape = sh; rec.rules = aeroFloorRules(fl, c, 35, 45);
    g = fl.design; area = (g.x_e - g.x_le) * 2 * g.b_m + 2 * g.outerExtra_m * (fl.outer.x1 - fl.outer.x0);
    mc(kB).mass_kg = mc(kB).mass_kg + getfield_or(dz, 'kgPerM2', 2.0) * (area - getfield_or(dz, 'areaRef', 2.3230 * 2 * 0.4755));
    [rec.floorClA, rec.floorCdA, rec.floorXcp, rec.floorZd] = aeroFloor(fl, 35, 45); rec.floorArea = area;
end
c.mass.components = mc;
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', info0.hFW0, 'BA0');
c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', info0.hFW0, 'BA0');
m = c.aero.maps.full; iF = find(m.hF_mm == 35); iR = find(m.hR_mm == 45);
rec.static = [m.ClA(iF, iR) m.CdA(iF, iR) m.CoP(iF, iR)]; rec.P = P;
rec.mass = sum([mc.mass_kg]);
end
