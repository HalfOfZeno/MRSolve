% d2data.m (22 Nov 2026, SHADOW runs/_dev/dash3) - deck data for car (d2): lap traces (scorer laps WITH telemetry, every lap time checked
% against S.timesRaw), suspension kinematics (F05C front + variant144 steering; RR5 rear), mass breakdown, aero map summary.
% Reads mhb/rad/mass_r6p3e_r3_d2.mat (written by d2score.m, job e133). Writes runs/_dev/dash3/deck_figs/*.csv + d2data.mat. Reads only elsewhere.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); DD = fullfile(R0, 'runs', '_dev', 'dash3'); FD = fullfile(DD, 'deck_figs'); SD = fullfile(DD, 'shadow');
addpath(fullfile(R0, 'runs', '_dev', 'body', 'work', 'helpers'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'aero2'), '-begin');
for f_ = {'fsApplyScoringConventions.m', 'fsQssVehicle.m'}, copyfile(fullfile(R0, 'scoring', 'private', f_{1}), fullfile(SD, f_{1})); end; addpath(SD); rehash;
L2 = load(fullfile(R0, 'runs', '_dev', 'mhb', 'rad', 'mass_r6p3e_r3_d2.mat')); car = L2.cM; S = L2.SM;
Cc = load(fullfile(R0, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
fprintf('car (d2): capped %.3f uncapped %.3f FSG %.3f\n', S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total);
%% 1. lap traces
t0 = tic; LT = fsLapTraces(car, ctx, S);
c = fsApplyScoringConventions(car, ctx.scoringCar); c.setup.arbFront_NmPerDeg = S.bars(1); c.setup.arbRear_NmPerDeg = S.bars(2); c.sim.ayScale = S.ayScale;
[veh_, ggv_, c] = fsQssVehicle(c); ft = tracks_fsae(c.sim.mesh_m, veh_); rA = lap_sim(ft.accel, veh_, ggv_, c.sim.n_loops); rS = lap_sim(ft.skidpad, veh_, ggv_, c.sim.n_loops);
ca = S.courses.autocross; ce = S.courses.endurance;
src = [{rA, ft.accel, 'accel', '', 'rule', 1, S.timesRaw.accel_s}; {rS, ft.skidpad, 'skidpad', '', 'rule', 1, S.timesRaw.skidpad_s}];
for k = 1:numel(LT.autocross), src(end + 1, :) = {LT.autocross{k}, ctx.tracks.autocross{k}, 'autocross', ca.slug{k}, ca.kind{k}, ca.weight(k), S.timesRaw.autocross_s(k)}; end %#ok<SAGROW>
for k = 1:numel(LT.endurance), src(end + 1, :) = {LT.endurance{k}, ctx.tracks.endurance{k}, 'endurance', ce.slug{k}, ce.kind{k}, ce.weight(k), S.timesRaw.endurance_s(k)}; end %#ok<SAGROW>
dmax = max(abs(cellfun(@(r) r.lap_time, src(:, 1)) - cell2mat(src(:, 7)))); fprintf('lap traces: %d laps, max |lap - scored| %.3g s (%.0f s)\n', size(src, 1), dmax, toc(t0));
if dmax > 1e-6, error('d2data:laps', 'a re-run lap differs from the scored time: traces not trusted'); end
ev = struct('event', {}, 'slug', {}, 'kind', {}, 'weight', {}, 'lap_time_s', {}, 'T', {});
for j = 1:size(src, 1)
    r = src{j, 1}; trk = src{j, 2}; s = r.s(:); col = @(f) double(reshape(r.(f), [], 1)); tt = col('t'); if isfield(r, 't_timing_start'), tt = tt - r.t_timing_start; end
    if isfield(trk, 'x') && isfield(trk, 'y'), xs = trk.x(:); ys = trk.y(:); else, th = cumtrapz(trk.s(:), trk.kappa(:)); xs = cumtrapz(trk.s(:), cos(th)); ys = cumtrapz(trk.s(:), sin(th)); end
    if numel(xs) ~= numel(s), ts = trk.s(:); xs = interp1(ts, xs, s, 'linear', 'extrap'); ys = interp1(ts, ys, s, 'linear', 'extrap'); end
    T_ = table(s, tt, col('V'), col('V') * 3.6, col('lat_g'), col('long_g'), col('throttle'), col('brake'), col('rpm'), col('gear'), xs, ys, ...
        'VariableNames', {'s_m', 't_s', 'V_mps', 'V_kph', 'lat_g', 'long_g', 'throttle', 'brake', 'rpm', 'gear', 'x_m', 'y_m'});
    nm = "d2_trace_" + string(src{j, 3}); if ~isempty(src{j, 4}), nm = nm + "_" + string(src{j, 4}); end
    writetable(T_, fullfile(FD, 'traces', nm + ".csv"), 'WriteMode', 'overwrite');
    ev(j) = struct('event', src{j, 3}, 'slug', src{j, 4}, 'kind', src{j, 5}, 'weight', src{j, 6}, 'lap_time_s', r.lap_time, 'T', T_);
end
% dashboard trace file (stageLapTraces / stageImportScoreMat format of runs/_dev/dash2/lap/job_lap_traces.m)
evD = struct('event', {}, 'slug', {}, 'kind', {}, 'weight', {}, 'lap_time_s', {}, 's', {}, 't', {}, 'V', {}, 'lat_g', {}, 'long_g', {}, 'throttle', {}, 'brake', {}, 'rpm', {}, 'gear', {}, 'x', {}, 'y', {}, 'xySource', {});
chk = struct('event', {}, 'lap_s', {}, 'scored_s', {});
for j = 1:numel(ev)
    T_ = ev(j).T; trk = src{j, 2}; if isfield(trk, 'x') && isfield(trk, 'y'), xsrc = 'track x / y'; else, xsrc = 'DERIVED: integrated from the track curvature'; end
    evD(j) = struct('event', ev(j).event, 'slug', ev(j).slug, 'kind', ev(j).kind, 'weight', ev(j).weight, 'lap_time_s', ev(j).lap_time_s, 's', T_.s_m, 't', T_.t_s, 'V', T_.V_mps, ...
        'lat_g', T_.lat_g, 'long_g', T_.long_g, 'throttle', T_.throttle, 'brake', T_.brake, 'rpm', T_.rpm, 'gear', T_.gear, 'x', T_.x_m, 'y', T_.y_m, 'xySource', xsrc);
    lbl = ev(j).event; if ~isempty(ev(j).slug), lbl = [lbl ' ' ev(j).slug]; end; chk(j) = struct('event', lbl, 'lap_s', ev(j).lap_time_s, 'scored_s', src{j, 7});
end
cars = struct('name', 'd2', 'note', 'MR003 car (d2) = (d1) + FW r4 hole L (BA1 parts swap), frame r6.3e, F05C / R05B; score job dash3 e133 (mhb/rad/d2score.m)', 'S', S, 'events', {evD}, 'check', {chk});
meta = struct('made', char(datetime('now')), 'job', 'runs/_dev/dash3/d2data.m', 'ctx', 'FS2027_ctx_v2c', 'ctxHash', ctx.hash, 'TminSource', ctx.TminSource);
save(fullfile(DD, 'MR003_d2_traces_dash.mat'), 'cars', 'meta');
evT = table(string({ev.event})', string({ev.slug})', string({ev.kind})', [ev.weight]', [ev.lap_time_s]', 'VariableNames', {'event', 'course', 'kind', 'weight', 'lap_time_s'});
writetable(evT, fullfile(FD, 'd2_laps_index.csv'));
%% rpm histogram (full throttle, time-weighted, AX and EN weighted by course weight)
edges = 3000:250:15000; hAX = zeros(1, numel(edges) - 1); hEN = hAX;
for j = 1:numel(ev)
    if ~any(strcmp(ev(j).event, {'autocross', 'endurance'})), continue, end
    T_ = ev(j).T; dt = [diff(T_.t_s); 0]; ft_ = T_.throttle >= 0.99 & dt > 0;
    w = zeros(1, numel(edges) - 1); bb = discretize(T_.rpm(ft_), edges); dd = dt(ft_); ok = ~isnan(bb); w = w + accumarray(bb(ok), dd(ok), [numel(edges) - 1 1])';
    if strcmp(ev(j).event, 'autocross'), hAX = hAX + ev(j).weight * w; else, hEN = hEN + ev(j).weight * w; end
end
hAX = hAX / sum(hAX); hEN = hEN / sum(hEN);
writetable(table(edges(1:end-1)', edges(2:end)', hAX', hEN', 'VariableNames', {'rpm_lo', 'rpm_hi', 'share_fullThrottle_AX', 'share_fullThrottle_EN'}), fullfile(FD, 'd2_rpm_histogram.csv'));
%% 2. kinematics
sk = readlines('C:\MR003_CAD\MR003_frame_r6p3e_skeleton.csv'); P = @(nm) pointRow(sk, nm);
hpF = car.geometry.hpFront; hpR = car.geometry.hpRear;
hpF.pushrod.inboardOnArm = P('FPRO_L'); hpF.bellcrank.pivot = P('FBCP_L'); hpF.bellcrank.axisDir = [-0.5597 -0.1315 -0.8182]; hpF.bellcrank.pushrodArmPoint0 = P('FBCPR_L');
hpF.bellcrank.damperArmPoint0 = P('FBCDA_L'); hpF.damper.chassisPoint = P('FDCP_L');
hpF.tie.inner0 = [-122.72 144.75 309.1408]; hpF.tie.outer0 = [-104.81906 554.83373 340.32774];   % variant144 (lead: issue now, 22 Nov)
R5 = readtable(fullfile(R0, 'runs', '_dev', 'rearact5', 'issue', 'MR003_rear_actuation_RR5_hardpoints.csv'), 'CommentStyle', '#', 'TextType', 'string');
g5 = @(nm) [R5.x(R5.point == nm) R5.y(R5.point == nm) R5.z(R5.point == nm)];
ax5 = g5("AXIS_L"); hpR.pushrod.inboardOnArm = g5("RPRO_L"); hpR.bellcrank.pivot = g5("RBCP_L"); hpR.bellcrank.axisDir = -ax5 / norm(ax5);
hpR.bellcrank.pushrodArmPoint0 = g5("RBCPR_L"); hpR.bellcrank.damperArmPoint0 = g5("RBCDA_L"); hpR.damper.chassisPoint = g5("RDCP_L"); hpR.bellcrank.halfSpan = 22.039;
th = linspace(-8, 8, 81); K = struct();
for ax = {'F', 'R'}
    if ax{1} == 'F', hp = hpF; else, hp = hpR; end
    d = deriveCornerGeometry(hp); sw = runCornerSweep(hp, d, th, 0);
    z = sw.wheelTravel(:); okk = sw.converged(:) & ~isnan(z); [z, o] = sort(z(okk)); f = @(v) v(okk); f2 = @(v) v(o);
    cam = f2(f(sw.camberDeg(:))); toe = f2(f(sw.toeDeg(:))); rc = f2(f(sw.rcHeight(:))); dl = f2(f(sw.damperLength(:))); cas = f2(f(sw.casterDeg(:))); kpi = f2(f(sw.kpiDeg(:)));
    MR = -gradient(dl, z); W = (z >= -25.5) & (z <= 33);
    T_ = table(z(W), cam(W), toe(W), rc(W), dl(W), MR(W), cas(W), kpi(W), 'VariableNames', {'wheelTravel_mm', 'camber_deg', 'toe_deg', 'rcHeight_mm', 'damperLength_mm', 'MR', 'caster_deg', 'KPI_deg'});
    writetable(T_, fullfile(FD, sprintf('kin_%s_heave.csv', ax{1}))); K.(ax{1}) = T_;
    i0 = find(abs(T_.wheelTravel_mm) == min(abs(T_.wheelTravel_mm)), 1); rms_ = @(v) sqrt(mean(v.^2));
    sel = abs(T_.wheelTravel_mm) <= 30;
    fprintf('%s: MR at ride %.3f (range %.3f-%.3f over -25..+32.7) | camber gain %.3f deg/10 mm | bump steer RMS (|z|<=30) %.3f deg | RC %.1f mm at ride\n', ax{1}, T_.MR(i0), ...
        min(T_.MR), max(T_.MR), 10 * (interp1(T_.wheelTravel_mm, T_.camber_deg, 10) - interp1(T_.wheelTravel_mm, T_.camber_deg, -10)) / 20, rms_(T_.toe_deg(sel) - T_.toe_deg(i0)), T_.rcHeight_mm(i0));
end
% steering sweep (front, ride height): road-wheel angles L and R vs rack travel; Ackermann
d = deriveCornerGeometry(hpF); rk = linspace(-33.84, 33.84, 29); dL = nan(size(rk)); dR = dL;
for i = 1:numel(rk), a = runCornerSweep(hpF, d, 0, rk(i)); dL(i) = a.toeDeg; b = runCornerSweep(hpF, d, 0, -rk(i)); dR(i) = b.toeDeg; end
toe0 = runCornerSweep(hpF, d, 0, 0).toeDeg; dL = dL - toe0; dR = -(dR - toe0);
writetable(table(rk', dL', dR', 'VariableNames', {'rack_mm', 'leftWheel_deg', 'rightWheel_deg'}), fullfile(FD, 'kin_F_steer.csv'));
fprintf('steer: wheel angles at full rack %.2f / %.2f deg\n', dL(end), dR(end));
%% 3. mass breakdown
mc = car.mass.components; T_ = struct2table(rmfield(mc, intersect(fieldnames(mc), {'corner'}))); writetable(T_, fullfile(FD, 'd2_mass_components.csv'));
m = [mc.mass_kg]; fprintf('mass: %d components %.2f kg (with driver if listed); CG x %.1f z %.1f mm\n', numel(mc), sum(m), sum(m .* [mc.x_mm]) / sum(m), sum(m .* [mc.z_mm]) / sum(m));
%% 4. aero maps of the scored car (BA1 parts swap; already shifted so the car's static = hF 35 / hR 45)
mp = car.aero.maps.full; hF = mp.hF_mm(:); hR = mp.hR_mm(:);
fprintf('aero map grid: hF %s ... size ClA %s\n', mat2str(hF([1 end])'), mat2str(size(mp.ClA)));
[~, jr] = min(abs(hR - 45)); [~, jf] = min(abs(hF - 35));
writetable(table(hF, mp.ClA(:, jr), mp.CdA(:, jr), mp.CoP(:, jr), 'VariableNames', {'hF_mm', 'ClA', 'CdA', 'CoP'}), fullfile(FD, 'd2_aero_vs_hF_hR45.csv'));
writetable(table(hR, mp.ClA(jf, :)', mp.CdA(jf, :)', mp.CoP(jf, :)', 'VariableNames', {'hR_mm', 'ClA', 'CdA', 'CoP'}), fullfile(FD, 'd2_aero_vs_hR_hF35.csv'));
save(fullfile(DD, 'd2data.mat'), 'ev', 'hAX', 'hEN', 'edges', 'K', 'rk', 'dL', 'dR', 'hpF', 'hpR');
disp('d2data DONE');
function p = pointRow(sk, nm)
r = sk(startsWith(sk, "POINT," + nm + ",")); v = split(r(1), ','); p = str2double(v(4:6))';
end
