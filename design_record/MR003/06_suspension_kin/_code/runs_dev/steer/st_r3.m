% st_r3.m (script; 21 Nov 2026, SHADOW runs/_dev/steer) - ergonomics r3 compact-rack candidates J1..J4 (rack forward / narrowed, Z 309.14, in-house end-flange mounts
% |Y| 100-118 r 24 [A]) + pose B with the NARRco clamp boxes raised 30 mm at the TRI Y 144.75 variant. Steering rows as e083 (st_eval; footwell rows OFF here,
% the r3 capsules are checked with fwCheck instead), tie <= 10 (NARRco), clr >= 3, rocker / links >= 3. Writes issue/st_r3_report.txt.
clear st_eval fwCheck; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); OUTS = fullfile(ST, 'issue');
fid = fopen(fullfile(OUTS, 'st_r3_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
[~, g00] = evaluateCornerR(STB.c0, setfield(STB.rp, 'tieRodAngleMax', 10)); STB.ng = numel(g00); rt = STB.rp.rackTravel; need = STB.rp.hairpinOuterSteer;
O = struct('koMargin', -1e3, 'tieMax', 10, 'tmpl', true, 'pedal', false, 'rkClr', 3);
J = {'J1', [-172.72 309.14 120.0 -104.82 554.83 340.33]; 'J2', [-182.72 309.14 120.0 -104.82 554.83 340.33]; 'J3', [-172.72 309.14 128.0 -104.82 554.83 340.33]; 'J4', [-172.72 309.14 120.0 -154.82 554.83 340.33]; ...
     'variant (ref)', [-122.72 309.1408 144.75 -104.81906 554.83373 340.32774]};
caps3 = fullfile(ST, 'MR003_footwell_capsules_r3.csv'); caps2 = fullfile(ST, 'MR003_footwell_capsules_r2.csv');
for k = 1:size(J, 1)
    [~, cin, m] = st_eval(J{k, 2}, STB, O); feas = m.ok && max(cin) <= 1e-3;
    if ~m.ok, say('%-14s corner solve FAILED\n', J{k, 1}); continue, end
    tNeed = rt * need / m.outer; cNeed = tNeed / (2 * 120 / 360);
    say('%-14s %s | Ack FL %5.1f %% (mean %5.1f) | bump RMS %.3f (heave +-30; per-wheel roll = same corner travel), toe@+30 %+.3f toe@-25 %+.3f | tie %4.1f deg (NARRco 10) | frame clr %5.2f (%s) | rocker / links %5.2f (%s)\n', ...
        J{k, 1}, fsb(feas), m.ackFL, m.ackMean, m.bumpRMS, m.toe30, m.toeM25, m.tie, m.clr, m.clrName, m.rkClr, m.rkName);
    say('               lock: outer %.2f at rack travel %.2f (need %.2f) -> travel for the hairpin %.2f mm, c-factor %.1f mm/rev at +-120 deg (now 101.65) | head r %.1f | suite rows violated %d\n', m.outer, rt, need, tNeed, cNeed, m.rHead, m.nViol);
    if k <= 4
        B2 = STB; B2.fwOpt = struct('clampMode', 'flange'); R = fwCheck(J{k, 2}, B2, caps3);
        for p = {'M95', 'F5'}, r = R(strcmp(R.pose, p{1}), :); [mn, i] = min(r.clearance_mm); say('               r3 %-4s min %6.1f mm (%s / %s) | %s\n', p{1}, mn, r.part{i}, r.capsule{i}, strjoin(arrayfun(@(j) sprintf('%s %.1f', r.part{j}, r.clearance_mm(j)), 1:height(r), 'UniformOutput', false), '; ')); end
    end
end
say('\nPOSE B (r2 capsules) with the NARRco clamp boxes raised 30 mm (top-hung clamps), TRI Y 144.75 variant:\n');
B3 = STB; B3.fwOpt = struct('clampDz', 30); R = fwCheck(J{5, 2}, B3, caps2); r = R(~strcmp(R.pose, 'E90_M95'), :); for j = 1:height(r), say('    %-7s %-34s %7.1f mm (%s)\n', r.pose{j}, r.part{j}, r.clearance_mm(j), r.capsule{j}); end
say('column UJ angles (U1 / U2 / U3 kept, pinion 50 mm forward, from the skeleton U points) [C cloud calc]: r6.3e 26.2 / 28.8 / 31.3 deg; J1 / J3 / J4 26.2 / 28.8 / 13.8; J2 (60 mm) 26.2 / 28.8 / 10.5\n');
fclose(fid);

function s = fsb(b)
if b, s = 'FEAS'; else, s = 'infe'; end
end
