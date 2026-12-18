function m = a2Map(m0, P, config, hFW0, label)
%A2MAP Shadow helper (aero rev B study, 20 Nov 2026): rebuild a ride-height map from the PARTS tables of the Python
% aero toolchain (familyB.state / mapgen.state), on the grid and with every sidecar field of an existing map m0.
%   m = a2Map(m0, P, config, hFW0, label)     config 'full' | 'wings' | 'front'; hFW0 = front-wing static clearance, mm
%   P.fw: th, ClA, CdAp, CdAi, xcp (free-air rows over pitch th, deg), cx, dz, xle, xlow, b (m), hcs, Ev (ground law)
%   P.rw: th, ClA, CdA, xcp, le_x, zc          P.ut = [ClA CdA frontShare z]      P.body = [CdA z]
% Same arithmetic as the Python generator: FW ClA = free * E(h/cx), induced drag * E^2 * Wieselsberger, profile * E;
% RW a function of pitch; undertray and body constants; CoP = front share including the parts' drag moments.
WB = 1.550; HA = 0.24; HPK = 0.10; RPK = 0.75; KRED = 0.3; EFL = 0.5;
HF = m0.hF_mm(:)'; HR = m0.hR_mm(:)'; nF = numel(HF); nR = numel(HR);
assert(isequal(size(m0.ClA), [nF nR]), 'a2Map: grid orientation');
f = P.fw; Ea = interp1(f.hcs, f.Ev, HA); dEa = (interp1(f.hcs, f.Ev, HA + 0.01) - interp1(f.hcs, f.Ev, HA - 0.01)) / 0.02;
Epk = RPK * interp1(f.hcs, f.Ev, HPK);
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
            u = P.ut; x = (1 - u(3)) * WB;
            sL = sL + u(1); sF = sF + u(1) * (WB - x) / WB; sD = sD + u(2); sM = sM + u(2) * u(4);
        end
        ClA(i, j) = sL; CdA(i, j) = sD + P.body(1); ClAF(i, j) = sF; CoP(i, j) = (sF - sM / WB) / sL;
        zD(i, j) = (sM + P.body(1) * P.body(2)) / CdA(i, j);
    end
end
m = m0; m.ClA = ClA; m.CdA = CdA; m.CoP = CoP; m.hFW0_mm = hFW0; m.xFWlow_m = f.xlow;
if isfield(m, 'ClA_F') && ~isempty(m.ClA_F), m.ClA_F = ClAF; end
if isfield(m, 'ClA_R') && ~isempty(m.ClA_R), m.ClA_R = ClA - ClAF; end
if isfield(m, 'zDrag_m') && ~isempty(m.zDrag_m), m.zDrag_m = zD; end
m.source = sprintf('aero rev B study %s (a2Map, %s FW%g)', label, config, hFW0);
end

function v = ip(x, xp, fp)
% numpy.interp: linear, held at the end values outside the table
v = interp1(xp(:), fp(:), min(max(x, min(xp)), max(xp)));
end

function w = wies(h, b)
% Wieselsberger induced-drag ground factor as package.py (McCormick), 0.033 < h/b < 0.25
hb = min(max(h / b, 0.033), 0.25); w = 1 - (1 - 1.32 * hb) / (1.05 + 7.4 * hb);
end
