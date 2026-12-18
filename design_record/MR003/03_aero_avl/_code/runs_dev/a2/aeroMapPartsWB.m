function m = aeroMapPartsWB(m0, P, config, hFW0, label)
%AEROMAPPARTS Ride-height aero map of the whole car from its PARTS (21 Nov 2026; tracked port of the rev B shadow
% helper runs/_dev/aero2/a2Map.m, extended with a modelled floor and a body / cooling drag item).
%
%   m = aeroMapParts(m0, P, config, hFW0, label)   config 'full' | 'wings' | 'front'; hFW0 front-wing static clearance mm
% m0 supplies the grid (hF_mm x hR_mm, matrices indexed (front, rear)) and every sidecar field; the result keeps them.
% PARTS P (areas per unit dynamic pressure, m^2; downforce +; x rearward from the front axle, m):
%   P.fw   front wing in ground effect: th, ClA, CdAp, CdAi, xcp (free-air rows over pitch th, deg), cx, dz, xle, xlow, b,
%          hcs, Ev (ground law E(h/c)) - the rev B toolchain tables (aero2/tc/familyB.py)
%   P.rw   rear wing: th, ClA, CdA, xcp, le_x, zc (rows over pitch)
%   P.ut   floor: EITHER [ClA CdA frontShare z] (constant placeholder, the rev B maps) OR a floor struct from
%          aeroFloorDefaults (/ aeroFloorShape), evaluated with aeroFloor at every (hF, hR) of the grid
%   P.body EITHER [CdA z] (constant placeholder) OR struct .CdA .z_m [.ClA .x_m] (aeroBodyDrag + aeroCoolingDesign)
% Arithmetic (identical to a2Map for the numeric P.ut / P.body, so the rev B maps are reproduced bit for bit):
%   FW ClA = free-air ClA(th) x E(h / c); profile drag x E; induced drag x E^2 x Wieselsberger ground factor;
%   RW a function of pitch only; floor and body as above; pitch th = atan((dR - dF) / WB);
%   CoP = front axle share including the parts' drag pitching moments: (sum ClA_i (WB - x_i) / WB - sum CdA_i z_i / WB) / ClA
WB = getfield_or(P, 'WB', 1.550); HA = 0.24; HPK = 0.10; RPK = 0.75; KRED = 0.3; EFL = 0.5;
HF = m0.hF_mm(:)'; HR = m0.hR_mm(:)'; nF = numel(HF); nR = numel(HR);
assert(isequal(size(m0.ClA), [nF nR]), 'aeroMapParts: grid orientation');
f = P.fw; Ea = interp1(f.hcs, f.Ev, HA); dEa = (interp1(f.hcs, f.Ev, HA + 0.01) - interp1(f.hcs, f.Ev, HA - 0.01)) / 0.02;
Epk = RPK * interp1(f.hcs, f.Ev, HPK);
floorStruct = isstruct(P.ut); bodyStruct = isstruct(P.body);
if floorStruct && strcmp(config, 'full')
    [HHR, HHF] = meshgrid(HR, HF);
    [uL, uD, uX, uZ] = aeroFloor(P.ut, HHF, HHR);
end
if bodyStruct
    bC = P.body.CdA; bZ = P.body.z_m; bL = getfield_or(P.body, 'ClA', 0); bX = getfield_or(P.body, 'x_m', 0.5 * WB);
else
    bC = P.body(1); bZ = P.body(2); bL = 0; bX = 0.5 * WB;
end
ClA = zeros(nF, nR); CdA = ClA; CoP = ClA; ClAF = ClA; zD = ClA;
for i = 1:nF
    for j = 1:nR
        dF = (HF(i) - 35) / 1000; dR = (HR(j) - 45) / 1000; th = atand((dR - dF) / WB);
        h = max(hFW0 + 1000 * (dF + (dR - dF) * f.xlow / WB), 0.5) / 1000; hc = h / f.cx;
        if hc > f.hcs(end), E = 1;
        elseif hc >= HA, E = interp1(f.hcs, f.Ev, hc);
        elseif hc >= HPK
            t = (hc - HPK) / (HA - HPK);
            E = (2 * t^3 - 3 * t^2 + 1) * Epk + (-2 * t^3 + 3 * t^2) * Ea + (t^3 - t^2) * (HA - HPK) * dEa;
        else, E = Epk * max(1 - KRED * (1 - hc / HPK), EFL);
        end
        wf = wies(h + 0.5 * f.dz, f.b) / wies(10, f.b);
        L = ip(th, f.th, f.ClA) * E; D = ip(th, f.th, f.CdAp) * E + ip(th, f.th, f.CdAi) * E^2 * wf;
        x = f.xle + ip(th, f.th, f.xcp); z = h + 0.5 * f.dz;
        sL = L; sF = L * (WB - x) / WB; sD = D; sM = D * z;
        if any(strcmp(config, {'full', 'wings'}))
            r = P.rw; L = ip(th, r.th, r.ClA); D = ip(th, r.th, r.CdA); x = r.le_x + ip(th, r.th, r.xcp);
            z = r.zc + dF + (dR - dF) * x / WB;
            sL = sL + L; sF = sF + L * (WB - x) / WB; sD = sD + D; sM = sM + D * z;
        end
        if strcmp(config, 'full')
            if floorStruct
                sL = sL + uL(i, j); sF = sF + uL(i, j) * (WB - uX(i, j)) / WB; sD = sD + uD(i, j); sM = sM + uD(i, j) * uZ(i, j);
            else
                u = P.ut; x = (1 - u(3)) * WB;
                sL = sL + u(1); sF = sF + u(1) * (WB - x) / WB; sD = sD + u(2); sM = sM + u(2) * u(4);
            end
        end
        if bL ~= 0, sL = sL + bL; sF = sF + bL * (WB - bX) / WB; end
        ClA(i, j) = sL; CdA(i, j) = sD + bC; ClAF(i, j) = sF; CoP(i, j) = (sF - sM / WB) / sL;
        zD(i, j) = (sM + bC * bZ) / CdA(i, j);
    end
end
m = m0; m.ClA = ClA; m.CdA = CdA; m.CoP = CoP; m.hFW0_mm = hFW0; m.xFWlow_m = f.xlow;
if isfield(m, 'ClA_F') && ~isempty(m.ClA_F), m.ClA_F = ClAF; end
if isfield(m, 'ClA_R') && ~isempty(m.ClA_R), m.ClA_R = ClA - ClAF; end
if isfield(m, 'zDrag_m') && ~isempty(m.zDrag_m), m.zDrag_m = zD; end
m.source = sprintf('aero rev B study %s (a2Map, %s FW%g)', label, config, hFW0);
if floorStruct || bodyStruct
    m.source = sprintf('aeroMapParts %s (%s FW%g; floor %s; body %s)', label, config, hFW0, ...
        ternary(floorStruct, 'aeroFloor', 'constant'), ternary(bodyStruct, sprintf('CdA %.3f', bC), 'constant'));
end
end

function v = ip(x, xp, fp)
% numpy.interp: linear, held at the end values outside the table
v = interp1(xp(:), fp(:), min(max(x, min(xp)), max(xp)));
end

function w = wies(h, b)
% Wieselsberger induced-drag ground factor as package.py (McCormick), 0.033 < h/b < 0.25
hb = min(max(h / b, 0.033), 0.25); w = 1 - (1 - 1.32 * hb) / (1.05 + 7.4 * hb);
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
