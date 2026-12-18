% e049: (A) RURAI tab re-design on r6.3c (PM-PT removed), same method as tabs_r6p3b final (welded-saddle doubler credit, r6.2 axis only with tilt <= 14);
% (B) front spring data of the car; (C) LC rebuild for the current car (MR003A + RB aero, r6.3c frame mass) against LC5 and the pickup-load change. Writes runs\_dev\mhb\final\e049_*.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); addpath(fullfile(R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'mhb'), '-begin'); rehash path;
% ---- (A)
s = fileread(fullfile(R0, 'runs', '_dev', 'mhb', 'mhbTabs63b_final.m')); k = strfind(s, '% ---- choice per pickup'); s = s(1:k - 1);
s = strrep(s, 'Me.members.tube(r) = {''C''};', 'Me.members.tube(r) = {''C''}; Me.members = Me.members(~isPair(Me, ''PM'', ''PT'') & ~isPair(Me, ''PM_'', ''PT_''), :); Me.members.tube(isPair(Me, ''CL'', ''CU'') | isPair(Me, ''CL'', ''PB'') | isPair(Me, ''DHb'', ''PM_'')) = {''B''}; Me.members.tube(isPair(Me, ''PL'', ''PU'')) = {''C''};');
s = strrep(s, 'C8 = {''FLFAI'', ''FLRAI'', ''FUFAI'', ''FURAI'', ''RLFAI'', ''RLRAI'', ''RUFAI'', ''RURAI''};', 'C8 = {''RURAI''};'); s = strrep(s, 'for k = 1:8', 'for k = 1:numel(C8)');
fid = fopen(fullfile(R0, 'runs', '_dev', 'mhb', 'mhbTabsRURAI63c.m'), 'w'); fwrite(fid, s); fclose(fid);
try, run(fullfile(R0, 'runs', '_dev', 'mhb', 'mhbTabsRURAI63c.m')); catch err, fprintf('RURAI ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
% ---- (B) + (C)
Z = load(fullfile(R0, 'runs', '_dev', 'dash2', 'lap', 'MR003A_traces.mat'), 'cR'); cR = Z.cR; mc = cR.mass.components; nm = {mc.name}; fprintf('car mass components total %.2f kg\n', sum([mc.mass_kg]));
kf = find(strncmp(nm, 'Chassis frame', 13)); fprintf('frame row %.3f kg -> 31.211 (r6.3c)\n', mc(kf).mass_kg); mc(kf).mass_kg = 31.211; cR.mass.components = mc; cR.chassis.torsionalStiffness_NmPerDeg = 922.7; fprintf('car total now %.2f kg (lead quotes 310.58)\n', sum([mc.mass_kg]));
f = fieldnames(cR.setup); for j = 1:numel(f), v = cR.setup.(f{j}); if contains(lower(f{j}), {'spring', 'rate', 'k_'}) || (isstruct(v) && any(contains(lower(fieldnames(v)), 'spring'))), fprintf('setup.%s: %s\n', f{j}, extractBefore(string(jsonencode(v)) + " ", min(strlength(string(jsonencode(v))) + 1, 400))); end, end
I6 = load(fullfile(R0, 'runs', '_dev', 'frame2', 'r6_inputs.mat')); LC5 = I6.LC5; LCn = loadCases(cR);
fprintf('\ncase | LC5 V ax ay | new V ax ay | sum |F| corners LC5 -> new (N)\n');
for j = 1:numel(LC5), a = LC5(j); b = LCn(j); sa = 0; sb = 0; for c = {'FL', 'FR', 'RL', 'RR'}, sa = sa + norm(a.corners.(c{1})); sb = sb + norm(b.corners.(c{1})); end
    fprintf('%d %-30.30s | %4.1f %6.2f %6.2f | %4.1f %6.2f %6.2f | %7.0f -> %7.0f (%+.1f %%)\n', j, a.name, a.V_mps, a.ax, a.ay, b.V_mps, b.ax, b.ay, sa, sb, 100 * (sb / sa - 1)); end
addpath(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs_r6p3b'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs_r6p2'), '-begin'); rehash path;
r62 = getfield(load(fullfile(R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62');
try
    T5 = tabPickupLoads(r62.car, LC5); Tn = tabPickupLoads(r62.car, LCn); sf = @(T) T.F_N .* (1.5 * strcmp(T.kind, 'ggv') + 1.15 * strcmp(T.kind, 'design'));
    pk = unique(T5.pickup); fprintf('\npickup | design max LC5 -> new (N) | change\n');
    for j = 1:numel(pk), a = max(sf(T5(strcmp(T5.pickup, pk{j}), :))); b = max(sf(Tn(strcmp(Tn.pickup, pk{j}), :))); if endsWith(pk{j}, '_L'), fprintf('%-8s %7.0f -> %7.0f (%+.1f %%)\n', pk{j}, a, b, 100 * (b / a - 1)); end, end
    save(fullfile(R0, 'runs', '_dev', 'mhb', 'final', 'e049_loads.mat'), 'LCn', 'T5', 'Tn', 'cR');
catch err, fprintf('pickup loads: %s\n', err.message); end
mrqStop = true;
