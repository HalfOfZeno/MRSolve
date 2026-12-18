function [ClA, CdA, xcp, zD, info] = aeroFloor(fl, hF_mm, hR_mm)
%AEROFLOOR Low-order undertray + diffuser in ground effect (21 Nov 2026, body / cooling / undertray study).
%
%   [ClA, CdA, xcp, zD, info] = aeroFloor(fl, hF_mm, hR_mm)   fl from aeroFloorDefaults; hF / hR any common size (mm,
%   floor-line heights at the front / rear axle: the flat floor is the straight line through them)
%   ClA  downforce area, m^2 (+ = down), RAW (the map's cfdFactor is applied downstream by aeroMap, like the wings)
%   CdA  drag area of the floor (diffuser ramp pressure drag + skin friction in excess of free stream), m^2
%   xcp  x of the floor downforce, m from the front axle;  zD  height of its drag line, m
%
% METHOD (one streamwise 1-D channel per lateral zone, then a 3-D edge factor; every constant is in aeroFloorDefaults
% with its source):
%  1. Channel between floor and ground, per unit width (Cooper, Harwood & Mallon, SAE 980030 / 2000-01-0354: the
%     underbody as a ground-effect diffuser "pump"): continuity u h = const, Bernoulli with an inlet loss zeta_in and
%     skin friction Cf u^2 / h up to the throat, and a diffuser pressure recovery Cp_e - Cp_t = eta * (u_t^2 - u_e^2) to
%     the exit, where the static pressure is the base pressure Cp_b. Solved for the throat speed:
%        u_t^2 = (1 - Cp_b) / (1 + lambda - eta (1 - (h_t / h_e)^2))
%     eta and Cp_b are CALIBRATED on the measured diffuser-inlet suction of the Senior & Zhang 17 deg bluff body
%     (Southampton; Senior PhD thesis 2002: Cp -2.15 / -2.33 / -2.60 at h/d 0.382 / 0.318 / 0.217; base Cp -0.19).
%  2. Force reduction below the ride height of maximum downforce h = 0.7 d theta (Ruhrmann & Zhang, J. Fluids Eng.
%     125, 2003; d = half-width of one diffuser channel, theta its mean angle): eta is reduced linearly with the
%     shortfall (to fl.kmin), as the downforce falls in Senior's regime C.
%  3. Edge leakage: the 1-D suction is a centre-line value; the floor's spanwise load shape (mean / centre) fl.kSpan
%     and the chordwise shift of its centre of pressure fl.dxcp come from an inviscid vortex lattice of the same floor
%     over a ground image (aeroVlmGround, via aeroFloorShape). Unfenced outer floor beyond the diffuser channels
%     carries fl.kOuter of the centre suction.
% Lift is only the underside suction on the plan area: the pressure over the floor's top is the body's business
% (aeroBodyDrag). Diffuser ramp pressure drag = int (-Cp) tan(angle) dA (projected); friction drag = Cf (u^2 - 1) dA
% where u > 1. Rules (T 2.2.1, T 2.1.3, T 8.2.x) are checked by aeroFloorRules, not here.
sz = size(hF_mm + hR_mm); hFv = hF_mm .* ones(sz); hRv = hR_mm .* ones(sz);
ClA = zeros(sz); CdA = ClA; xcp = ClA; zD = ClA; info = struct('zones', {cell(sz)});
for k = 1:numel(hFv)
    [ClA(k), CdA(k), xcp(k), zD(k), z] = onePoint(fl, hFv(k), hRv(k));
    info.zones{k} = z;
end
end

function [L, D, xc, zd, Z] = onePoint(fl, hF, hR)
WB = fl.WB_m; n = fl.nx;
L = 0; M = 0; D = 0; Dz = 0; Z = struct('name', {}, 'ClA', {}, 'CdA', {}, 'Cpt', {}, 'eta', {}, 'kred', {}, 'AR', {});
for iz = 1:numel(fl.zones)
    zn = fl.zones(iz);
    x = linspace(fl.x_le, zn.x_e, n)';
    hl = (hF + (hR - hF) * x / WB) / 1000;                                   % flat-floor line, m
    rise = interp1(zn.roof_x(:), zn.roof_dz(:), x, 'linear', 0);              % diffuser roof above the floor line, m
    rise(x < zn.roof_x(1)) = 0;
    kick = getfield_or(fl, 'inletKick_m', 0) * max(0, 1 - (x - fl.x_le) / max(getfield_or(fl, 'inletL_m', 0.15), 1e-6)).^2;   % raised leading edge (inlet)
    h = max(hl + rise + kick, fl.hMin_m);
    up = x <= zn.roof_x(1) + 1e-12;                                          % upstream of the diffuser start
    [ht, it] = min(h(up)); he = h(end); hle = h(1);
    thM = atan((he - ht) / max(zn.x_e - x(it), 1e-3));                       % mean diffuser angle, rad
    d = zn.halfWidthChannel_m;
    r = ht / (0.7 * d * max(thM, 1e-6));
    kr = 1; if r < 1, kr = max(fl.kmin, 1 - fl.kslope * (1 - r)); end
    eta = fl.eta0 * kr * etaAngle(fl, rad2deg(thM));
    xs = x(1:it); hs = h(1:it);
    if it > 1, Ifr = trapz(xs, ht^2 ./ hs.^3); else, Ifr = 0; end
    lam = fl.zetaIn * (ht / hle)^2 + fl.Cf * Ifr;
    ARr = 1 - (ht / he)^2;
    ut2 = (1 - fl.Cpb) / max(1 + lam - eta * ARr, 0.05);
    u2 = ut2 * (ht ./ h).^2;
    fr = [0; cumsum(0.5 * (ht^2 ./ h(2:end).^3 + ht^2 ./ h(1:end-1).^3) .* diff(x))];
    Cp = zeros(n, 1);
    Cp(1:it) = 1 - u2(1:it) - fl.zetaIn * ut2 * (ht / hle)^2 - fl.Cf * ut2 * fr(1:it);
    Cpt = Cp(it);
    Cp(it:end) = Cpt + eta * (ut2 - u2(it:end));
    w = 2 * zn.halfWidth_m * zn.kSpan;                                       % both sides, edge-leakage weighted
    s = -Cp;                                                                  % suction
    Lz = w * trapz(x, s);
    Mz = w * trapz(x, s .* x) + Lz * zn.dxcp;                                % moment about x = 0 (lattice shift dxcp)
    slope = [diff(rise) ./ diff(x); 0];
    Dr = w * trapz(x, s .* max(slope, 0));                                    % ramp pressure drag
    Df = 2 * zn.halfWidth_m * fl.Cf * trapz(x, max(u2 - 1, 0));               % excess skin friction
    L = L + Lz; M = M + Mz; D = D + Dr + Df; Dz = Dz + (Dr + Df) * mean(h);
    Z(end + 1) = struct('name', zn.name, 'ClA', Lz, 'CdA', Dr + Df, 'Cpt', Cpt, 'eta', eta, 'kred', kr, 'AR', he / ht); %#ok<AGROW>
end
% outer (unfenced) floor between the wheels, outboard of the channels: kOuter of the local channel suction
if isfield(fl, 'outer') && ~isempty(fl.outer) && fl.outer.halfWidthExtra_m > 0
    o = fl.outer; zs = Z(1);
    Lo = 2 * o.halfWidthExtra_m * (o.x1 - o.x0) * (-zs.Cpt) * fl.kOuter;
    L = L + Lo; M = M + Lo * 0.5 * (o.x0 + o.x1);
end
if abs(L) > 1e-6, xc = M / L; else, xc = 0.5 * (fl.x_le + fl.zones(1).x_e); end   % no lift: the plan centre (no 0/0)
zd = Dz / max(D, 1e-9);
end

function e = etaAngle(fl, thDeg)
% recovery efficiency vs mean angle: the calibration angle (17 deg, Senior & Zhang) and below keeps eta0; above it the
% recovery falls linearly to fl.etaAt20 x eta0 at 20 deg (the steepest diffuser of Ruhrmann & Zhang), no extrapolation
if thDeg <= 17, e = 1; elseif thDeg <= 20, e = 1 - (1 - fl.etaAt20) * (thDeg - 17) / 3; else, e = fl.etaAt20 * max(0.5, 1 - 0.05 * (thDeg - 20)); end
end
