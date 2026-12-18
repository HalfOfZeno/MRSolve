% mass_r2.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad) - item-6 roll-up AUDIT + reconciliation + re-score (coordinator / systems r2 agent).
% Start: item-6 r1 car (mass_r6p3e_r1.mat). Reconciled base = r1 + the LV battery row (BSLi 1.194 kg, packaging r0: missing, the systems LV row excludes it and the
% base 'Electrics + battery' 5.0 kg @ Z 120 placeholder was REPLACED by LV electrical 4.025 only) + the seat shell at its brep CG (863, 0, 326) instead of the old seat-row CG.
% (b) + systems r2 rows: pedal box 4.150, fuel system 0.960 (pump into the tank), tank dry 2.669 incl. pump (replaces 2.00), remote oil filter 1.287 (0.30 kg out of the engine).
% (c) + low-CG layout group rows (systems r2 proposal): LV electrical -> (850.3, -207.3, 395.7), shifter -> (1534.0, 87.2, 417.7).
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); rehash;
Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); L1 = load(fullfile(RD, 'mass_r6p3e_r1.mat')); c1 = L1.cM; S1 = L1.SM;
fid = fopen(fullfile(RD, 'mass_r2.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
nmr = @(mc, s) find(strncmp({mc.name}, s, numel(s)), 1);
say(['AUDIT of the item-6 rows (base car row -> item-6 row; status):\n' ...
 '  Chassis frame 31.91 -> 31.93 r6.3e [REPLACED]\n  Engine + gearbox 58.00 -> 58.00 [kept; r2: -0.30 oil filter moved out]\n  Driver 75.00 [kept]\n' ...
 '  Fuel + tank 8.00 -> 6.202 = tank r1 2.00 + fuel 4.21 [REPLACED; r2: tank dry 2.669 incl. pump]\n' ...
 '  Seat, pedals, controls, steering 10.00 -> 9.77 = pedal box 4.105 + steering r1 2.289 + lower column 0.832 + seat shell 2.549 [REPLACED, not added: steering r1 is INSIDE this row]\n' ...
 '    (flaw found: the seat shell was given the OLD row CG (507, 0, 191); the brep CG is (863, 0, 326) -> corrected here)\n' ...
 '  Front wing 2.36 -> 2.70 [REPLACED]  Rear wing 4.10 -> 5.58 (incl. S1 2.34) [REPLACED]\n' ...
 '  Undertray, sidepods, bodywork 12.85 (+0.6 A) -> r1 12.46 (agent 15.01 - seat shell 2.55; floor 3.42, closures 3.94 incl. ducts / windows, Al / SS panels 3.53 incl. firewalls, mounts 0.78, fasteners 0.79) [REPLACED]\n' ...
 '  Radiator + cooling 11.20 -> A r1 12.41 (cores, fan, shrouds / necks / filler / frame 1.07, hoses + water 3.30) [REPLACED]; possible overlap: shrouds (rad row) vs ducts (bodywork closures) - agent to confirm\n' ...
 '  Electrics + battery 5.00 @ Z 120 -> LV electrical 4.025 @ Z 450 [REPLACED]; LV battery 1.194 NOT present anywhere -> MISSING (added here)\n' ...
 '  Exhaust 4.00, Differential 8.00, Half shafts 0.60 [kept]\n  Brake hydraulics, pedal box 2.00 -> brake lines 0.739 [REPLACED; masters in the pedal box]\n' ...
 '  Suspension links 8.00 -> 9.99 (+ rockers r1 0.39 + wishbone nodes 1.6) [ADDED on the allowance]\n' ...
 '  Misc allowance 18.00 -> 11.67 (fluids 2.278, harness mounts 0.549, shifter 1.936, fuel system 1.564 MOVED OUT into own rows) [RE-ALLOCATED, not double]\n' ...
 '    possible overlap left inside misc: "fasteners, looms" vs bodywork fasteners 0.79 / mounts 0.78 and harness mounts 0.549 - flagged, not removed\n' ...
 '  Shifter 1.936: NEW row taken out of the misc allowance (not on top of a placeholder); LV tray 0.33 [ADDED, radiator agent r1]\n\n']);
% (a) reconciled base
mc = c1.mass.components; js = nmr(mc, 'Seat');
seat = [4.1046 -311.7 -24.0 227.6; 2.2893 249.9 2.1 627.7; 0.8318 -106.6 3.7 484.1; 2.549 863 0 326];
mc = setGroup(mc, js, seat); mc(end + 1) = mc(js); mc(end).name = 'LV battery BSLi [S packaging r0]'; mc(end).mass_kg = 1.194; mc(end).x_mm = 941.6; mc(end).y_mm = -181.3; mc(end).z_mm = 140.9;
cA = c1; cA.mass.components = mc;
% (a') overlaps resolved [A]: misc row is literally 'fasteners, looms, ballast allowance' -> the itemised bodywork fasteners / inserts 0.79 + bodywork mounts 0.78 +
% harness mounts 0.549 = 2.119 kg duplicate it and come off misc in full; radiator row 'shrouds / necks ...' 1.07 vs bodywork r1 closures 'ducts': the duct shell is
% counted once in bodywork, so its r0 json mass (GFRP radiator duct 0.531 kg) comes off the radiator row (the rest of the 1.07 = necks / filler / frame / isolators stays).
mA2 = mc; jm = nmr(mA2, 'Misc'); mA2(jm).mass_kg = mA2(jm).mass_kg - 2.119; jr = nmr(mA2, 'Radiator'); mA2(jr).mass_kg = mA2(jr).mass_kg - 0.531;
say('(a'') misc %.3f -> %.3f kg [A, remaining allowance unchanged otherwise]; radiator row %.3f -> %.3f kg\n', mc(jm).mass_kg, mA2(jm).mass_kg, mc(jr).mass_kg, mA2(jr).mass_kg);
cA2 = c1; cA2.mass.components = mA2;
% (b) + systems r2 (built on (a''))
mb = mA2; seat(1, :) = [4.150 -312.7 -24.9 227.9]; mb = setGroup(mb, js, seat);
jf = nmr(mb, 'Fuel + tank'); mb = setGroup(mb, jf, [2.669 963.2 75.4 167.9; 4.202 929.9 58.2 126.8]);
jp = nmr(mb, 'Fuel system'); mb(jp).mass_kg = 0.960; mb(jp).x_mm = 1084.3; mb(jp).y_mm = 62.0; mb(jp).z_mm = 389.5;
je = nmr(mb, 'Engine'); mb(je).mass_kg = mb(je).mass_kg - 0.30; mb(end + 1) = mb(je); mb(end).name = 'Remote oil filter [S systems r2]'; mb(end).mass_kg = 1.287; mb(end).x_mm = 1329.1; mb(end).y_mm = 111.3; mb(end).z_mm = 215.3;
cB = c1; cB.mass.components = mb;
% (c) + low-CG group rows
mcL = mb; jl = nmr(mcL, 'Electrics'); mcL(jl).x_mm = 850.3; mcL(jl).y_mm = -207.3; mcL(jl).z_mm = 395.7; jsh = nmr(mcL, 'Pneumatic shifter'); mcL(jsh).x_mm = 1534.0; mcL(jsh).y_mm = 87.2; mcL(jsh).z_mm = 417.7;
cC = c1; cC.mass.components = mcL;
V = {'item-6 r1 (e093)', c1, S1; '(a) reconciled base (+ LV battery, seat shell CG)', cA, []; '(a'') (a) - overlaps (misc -2.119, rad duct -0.531) [A]', cA2, []; '(b) (a'') + systems r2 rows', cB, []; '(c) (b) + low-CG layout rows', cC, []};
say('variant,mass_kg,CG_X,CG_Y,CG_Z,front_share,capped,uncapped,FSG,t_accel,t_skid,t_AX,t_endu_lap\n');
for k = 1:size(V, 1)
    c = V{k, 2}; if isempty(V{k, 3}), V{k, 3} = fsScoreCar(c, ctx, 'qss'); end; S = V{k, 3}; m = [c.mass.components.mass_kg]; M_ = sum(m); X_ = m * [c.mass.components.x_mm]' / M_; Z_ = m * [c.mass.components.z_mm]' / M_; Y_ = m * arrayfun(@(q) getfield_or(q, 'y_mm', 0), c.mass.components)' / M_;
    say('%s,%.2f,%.1f,%.1f,%.1f,%.4f,%.3f,%.4f,%.4f,%s\n', V{k, 1}, M_, X_, Y_, Z_, 1 - X_ / (1000 * c.geometry.wheelbase_m), pts(S), strjoin(arrayfun(@(x) sprintf('%.3f', x), S.times(:)', 'UniformOutput', false), ','));
end
d = @(a, b) pts(V{a, 3}) - pts(V{b, 3});
say('\ndeltas (capped / uncapped / FSG): (a) - r1 %s | (a'') - (a) %s | (b) - (a'') [systems r2 rows alone] %s | (c) - (b) [low-CG rows] %s | (c) - (a'') [r2 + low-CG] %s\n', mat2str(d(2, 1), 4), mat2str(d(3, 2), 4), mat2str(d(4, 3), 4), mat2str(d(5, 4), 4), mat2str(d(5, 3), 4));
cM = cB; SM = V{4, 3}; save(fullfile(RD, 'mass_r6p3e_r2.mat'), 'cM', 'SM'); cM = cC; SM = V{5, 3}; save(fullfile(RD, 'mass_r6p3e_r2lowCG.mat'), 'cM', 'SM'); fclose(fid);

function mc = setGroup(mc, j, G)
m = sum(G(:, 1)); mc(j).mass_kg = m; mc(j).x_mm = G(:, 1)' * G(:, 2) / m; mc(j).y_mm = G(:, 1)' * G(:, 3) / m; mc(j).z_mm = G(:, 1)' * G(:, 4) / m;
end
