function E = ieEnvelopesRevB(S, opts)
%IEENVELOPESREVB MR003 intake / exhaust keep-outs, rev B (16 Nov 2026), drop-in for chassis/engineEnvelopes.m.
% Built from the team engine solid (OneDrive ReferenceComponents/CBR600RR_2006.stp, the Inventor B-rep; same part frame
% as CBR600RR_engine_frame.csv) and MRSolve's D1/D3 data. Doc: MR003/MR003_intake_exhaust_envelopes_revB.md (project).
%
%   E = ieEnvelopesRevB(S)                 S = frameStations output (uses S.engineShift, S.enginePose, S.post.x)
%   E = ieEnvelopesRevB(S, struct('include', {{'deliver','alt'}}))   also returns the alternates (filter C, route R1s)
%   E  struct array, same fields as engineEnvelopes: .name .kind .P (n x 3, mm, car frame) .r (mm) .clr (mm, to frame)
%      plus .rides ('engine' | 'frame'), .status, .clrHeat (shielded clearance to heat-sensitive parts, exhaust only),
%      .clrFuel (CV 2.2.3, exhaust only)
%
% Data: MR003_ie_capsules_revB.csv (sparse WAYPOINTS; resampled here every <= 10 mm, like engineEnvelopes>cap), at the MR002E base pose (engine exactly as partGeometry places
% the CAD cloud with engineShift 0, pitch 0, dz 0; rear post at X 1720). Each element is a CAPSULE chain (axis points
% <= 10 mm apart, radius r) or, for the plenum, the convex hull of its 16 corner points sampled as a surface cloud with
% r = 0 (it covers runner lengths 200-270 mm), so checkFrameRules>cloudClear measures
% surface-to-tube distance as (axis distance - r) for both.
% Transform (same as engineEnvelopes / partGeometry):
%   rides 'engine': X + engineShift, then pitch about S.enginePose.pivot_xz by th_deg (nose-up +), then + dz
%   rides 'frame' : X + (S.post.x - 1720)   (tailpipe + muffler hang on the rear frame via a slip joint)
if nargin < 2, opts = struct(); end
inc = getfield_or(opts, 'include', {'deliver'});
% 16 Nov 2026 (19:30 UTC): default = REV C (proposals/ie_revC: runner reserve 230, secondaries +6 mm, filter F1 a
% vertical Ø110 cone at (1460, -120, 900)); rev B stays loadable with opts.file = ..._revB.csv
f = getfield_or(opts, 'file', fullfile(suiteRoot(), 'data', 'car', 'MR003', 'MR003_ie_capsules_revC.csv'));
T = readtable(f, 'TextType', 'string', 'Delimiter', ',');
T = T(ismember(T.status, string(inc)), :);
names = unique(T.name, 'stable');
E = struct('name', {}, 'kind', {}, 'P', {}, 'r', {}, 'clr', {}, 'rides', {}, 'status', {}, 'clrHeat', {}, 'clrFuel', {});
dX = getfield_or(S, 'engineShift', 0);
for k = 1:numel(names)
    R = T(T.name == names(k), :);
    R = sortrows(R, 'i');
    V = [R.x R.y R.z];
    if R.group(1) == "hull", P = hullCloud(V, 10); else, P = resamplePoly(V, 10); end
    if R.rides(1) == "engine"
        P(:, 1) = P(:, 1) + dX;
        if isfield(S, 'enginePose')
            ep = S.enginePose; pv = ep.pivot_xz; c = cosd(ep.th_deg); sn = sind(ep.th_deg);
            dx = P(:, 1) - pv(1); dz = P(:, 3) - pv(2);
            P(:, 1) = pv(1) + dx * c + dz * sn; P(:, 3) = pv(2) - dx * sn + dz * c + ep.dz;
        end
    else
        P(:, 1) = P(:, 1) + (S.post.x - 1720);
    end
    E(end + 1) = struct('name', char(names(k)), 'kind', char(R.kind(1)), 'P', P, 'r', R.r_mm(1), ...
        'clr', R.clr_frame_mm(1), 'rides', char(R.rides(1)), 'status', char(R.status(1)), ...
        'clrHeat', R.clr_heat_shielded_mm(1), 'clrFuel', R.clr_fuel_mm(1)); %#ok<AGROW>
end
end

function P = resamplePoly(V, step)
% polyline V (m x 3) sampled every <= step mm (same as engineEnvelopes>cap)
P = V(1, :);
for i = 1:size(V, 1) - 1
    n = max(2, ceil(norm(V(i + 1, :) - V(i, :)) / step) + 1); t = linspace(0, 1, n)';
    P = [P; V(i, :) + t(2:end) .* (V(i + 1, :) - V(i, :))]; %#ok<AGROW>
end
end

function P = hullCloud(V, step)
% surface points of the convex hull of V, every <= step mm (barycentric grid on each hull triangle)
K = convhulln(V); P = zeros(0, 3);
for t = 1:size(K, 1)
    a = V(K(t, 1), :); b = V(K(t, 2), :); c = V(K(t, 3), :);
    n = ceil(max(norm(b - a), norm(c - a)) / step);
    for i = 0:n
        for j = 0:n - i
            P(end + 1, :) = a + (b - a) * i / n + (c - a) * j / n; %#ok<AGROW>
        end
    end
end
P = unique(round(P, 2), 'rows');
end
