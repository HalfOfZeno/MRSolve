function E = engineEnvelopes(S)
%ENGINEENVELOPES STOPGAP intake and exhaust keep-out envelopes that ride with the engine pose (16 Nov 2026, user:
% "prepare the stopgap, but make sure you're making intelligent assumptions"). Replaced by the intake / exhaust intent
% chat's envelopes (Handoffs/MR003_intake_exhaust_intent_kickoff.md) when they arrive.
%
%   E = engineEnvelopes(S)       S = frameStations output (uses S.engineShift, S.enginePose, S.engine.spr)
%   E  struct array: .name .kind ('intake' | 'exhaust') .P (n x 3 axis points, mm, car frame) .r (capsule radius, mm)
%      .clr (required surface clearance to frame tubes, mm)
%
% Each element is a CAPSULE (an axis polyline with a radius), sampled every <= 10 mm, so the existing point-cloud
% clearance check (checkFrameRules>cloudClear) measures capsule-surface to tube-surface as (axis distance - r).
% Coordinates are written for the MR002E base engine pose (car frame: X rearward, Z up, Y as the CAD skeleton) and
% moved with the engine exactly like its CAD cloud (partGeometry): X shift, pitch about the countershaft, height.
%
% ASSUMPTIONS (CBR600RR PC37, forward-inclined inline four; engine faces forward, read off the CAD cloud: head front
% face X ~1141 at Z 420-576, head top Z ~640 at X 1200-1260, rear slope of the head X 1380-1440 Z 620-577):
%   INTAKE (zone B of the MR002F powertrain plan, above the engine, behind the main hoop):
%     runners  4 x OD ~40 (r 22), from the throttle flanges on the rear slope of the head (X 1390, Z 600, Y +-35 /
%              +-105: 70 mm bore pitch assumed) rising 45 deg up-and-rearward, 200 mm long (FS NA CBR600 runners
%              150-250 mm; tuned below the restrictor choke onset ~12.6-14 krpm)
%     plenum   a cylinder across the car, r 60 x 340 mm (~3 L internal: 4-6 x the 0.6 L displacement, FS practice
%              2-4 L), centre X 1580, Z 790
%     restrictor + diffuser + throttle body + filter: one r 35 capsule from the plenum end forward-up to X 1450, Z 960,
%              on the CHAIN side (away from the exhaust), staying under the main-hoop braces
%     clearance 15 mm (vibration, hose clamps)
%   EXHAUST (the side OPPOSITE the output sprocket; MR002F plan: chain left, exhaust right):
%     primaries 4 x r 22 from the front-face ports (X 1141, Z 500, Y +-35 / +-105) forward-down to X 1095, Z 420,
%              then down-and-outboard to the collector start (X 1110, |Y| 150, Z 230)
%     collector run  r 30, low and rearward to X 1450, |Y| 200, Z 200, then rising to the muffler inlet
%              (X 1690, |Y| 160, Z 620): above the half shaft and the rear-post mid lateral (Z 513)
%     muffler  r 55 (OD ~110) x 210 mm, X 1720 -> 1930, |Y| 150, Z 625 -> 590, between the rear-post mid (Z 513) and top
%              (Z 723) laterals; outlet inside
%              CV 3.1.2 (<= 450 mm behind the rear axle, <= 600 mm high) - checked by checkFrameRules
%     clearance 25 mm (heat, CV 3.1.4 forbids header wrap)
sp = sign(S.engine.spr(2)); if sp == 0, sp = -1; end
s = -sp;                                        % exhaust side: opposite the sprocket / chain
cyl = [-105 -35 35 105];
E = struct('name', {}, 'kind', {}, 'P', {}, 'r', {}, 'clr', {});
for k = 1:4
    E(end + 1) = cap(sprintf('intake runner %d', k), 'intake', [1390 cyl(k) 600; 1531 cyl(k) 741], 22, 15); %#ok<AGROW>
end
E(end + 1) = cap('plenum', 'intake', [1580 -170 790; 1580 170 790], 60, 15);
E(end + 1) = cap('restrictor + diffuser + throttle', 'intake', [1580 sp * 170 790; 1450 sp * 180 960], 35, 15);
for k = 1:4
    E(end + 1) = cap(sprintf('exhaust primary %d', k), 'exhaust', [1141 cyl(k) 500; 1095 cyl(k) 420; 1110 s * 150 230], 22, 25); %#ok<AGROW>
end
E(end + 1) = cap('exhaust collector run', 'exhaust', [1110 s * 150 230; 1450 s * 200 200; 1690 s * 160 620], 30, 25);
E(end + 1) = cap('muffler', 'exhaust', [1720 s * 150 625; 1930 s * 150 590], 55, 25);
% ride with the engine (as partGeometry moves the CAD cloud) - except the MUFFLER, which hangs on the rear frame on a
% slip / flex joint (16 Nov 2026: a muffler riding with the engine pitch went over the CV 3.1.2 height limit): it moves
% with the rear-post station (wheelbase) only
dX = getfield_or(S, 'engineShift', 0);
iM = strcmp({E.name}, 'muffler');
E(iM).P(:, 1) = E(iM).P(:, 1) + (S.post.x - 1720);          % 1720 = the MR002E rear-post X the muffler was drawn on
for k = find(~iM)
    P = E(k).P; P(:, 1) = P(:, 1) + dX;
    if isfield(S, 'enginePose')
        ep = S.enginePose; pv = ep.pivot_xz; c = cosd(ep.th_deg); sn = sind(ep.th_deg);
        dx = P(:, 1) - pv(1); dz = P(:, 3) - pv(2);
        P(:, 1) = pv(1) + dx * c + dz * sn; P(:, 3) = pv(2) - dx * sn + dz * c + ep.dz;
    end
    E(k).P = P;
end
end

function e = cap(name, kind, V, r, clr)
% polyline V (m x 3) sampled every <= 10 mm
P = V(1, :);
for i = 1:size(V, 1) - 1
    n = max(2, ceil(norm(V(i + 1, :) - V(i, :)) / 10) + 1); t = linspace(0, 1, n)';
    P = [P; V(i, :) + t(2:end) .* (V(i + 1, :) - V(i, :))]; %#ok<AGROW>
end
e = struct('name', name, 'kind', kind, 'P', P, 'r', r, 'clr', clr);
end
