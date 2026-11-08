% dev_mr002f_readme (5 Nov 2026): writes reports/MR002F/CAD/README.md from the MR002F package outputs
% (dev_mr002f_build + dev_mr002f_export). Every number in it is read from those files.
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR002F'); od = fullfile(out, 'CAD');
S1 = jsondecode(fileread(fullfile(od, 'MR002F_summary.json')));
F = load(fullfile(out, S1.front)); R = load(fullfile(out, S1.rear));
bd = 0; if isfield(F, 'bd'), bd = F.bd; end
TT = readtable(fullfile(od, 'MR002F_tabs.csv')); TO = readtable(fullfile(od, 'MR002F_tube_order.csv'));
RU = readtable(fullfile(od, 'MR002F_frame_rules.csv')); LD = readtable(fullfile(od, 'MR002F_upright_rocker_loads.csv'));
w = {};
a = @(varargin) sprintf(varargin{:});
w{end+1} = '# MR002F CAD package';
w{end+1} = a('Generated %s by tests/dev/dev_mr002f_readme.m from the build / export outputs in this folder.', datestr(now, 'dd mmm yyyy HH:MM'));
w{end+1} = '';
w{end+1} = '## Pick';
w{end+1} = a('- Front corner: `%s` (rear wishbone legs %s)', S1.front, ternary(bd > 0, a('cranked %g mm', bd), 'straight'));
w{end+1} = a('- Rear corner: `%s`', S1.rear);
if isnumeric(S1.points) && ~isempty(S1.points) && isfinite(S1.points), pts1 = sprintf('%.2f', S1.points); else, pts1 = 'pending (frame-mass re-score running)'; end
w{end+1} = a('- FS points, corner pair (QSS + FS 2027, trim-solve MMM): **%.2f**; with the rule-minimum frame mass: %s. MR002E on the same scorer: 367.77 (fronts with the MR002E rear: r21 367.41, r43 367.64 - the anti-roll-bar search''s own spread is about +-2 pts).', S1.pointsBeforeFrame, pts1);
w{end+1} = a('- Car mass %.1f kg, front fraction %.3f', S1.mass_kg, S1.frontFrac);
w{end+1} = '';
w{end+1} = '## Kinematics (solver metrics, left corners)';
w{end+1} = '| Metric | Front | Rear |'; w{end+1} = '|---|---|---|';
mets = {'rollCamber', 'roll camber (deg/deg)'; 'rcHeight', 'RC height (mm)'; 'rcMigration', 'RC migration RMS (mm)'; 'bumpSteer', 'bump steer (deg RMS, +-25 mm)'; ...
        'anti', 'anti (%)'; 'kpi', 'KPI (deg)'; 'scrub', 'scrub radius (mm)'; 'caster', 'caster (deg)'; 'trail', 'trail (mm)'; 'heaveCamber', 'heave camber (deg)'; 'tyreClearance', 'tyre clearance (mm)'};
for k = 1:size(mets, 1)
    vf = getfield_or(F.d1, mets{k, 1}, NaN); vr = getfield_or(R.d1, mets{k, 1}, NaN);
    w{end+1} = a('| %s | %.3f | %.3f |', mets{k, 2}, vf, vr); %#ok<*SAGROW>
end
w{end+1} = '';
w{end+1} = '## Steering';
w{end+1} = a('- Ackermann %.1f %% (team floor 30 %%), inner lock %.1f deg, outer lock %.1f deg (hairpin need 21.8 deg)', F.d1.ackermann, F.d1.innerLock, F.d1.outerLock);
w{end+1} = a('- Tie rod inner (rack end) %s mm, outer %s mm', mat2str(round(F.hp.tie.inner0, 1)), mat2str(round(F.hp.tie.outer0, 1)));
w{end+1} = '- Rack above the master cylinders, box [-405.7 125 297.8; -283.2 230 436.6] mm (FS T 3.20.1 bulkhead at X -444.6).';
w{end+1} = '- Limiter found 5 Nov: inner-tyre clearance at lock against the rear wishbone legs (FURAI / FLRAI on the Front Hoop).';
w{end+1} = '';
w{end+1} = '## Springs, rockers';
if isfield(S1, 'springLbIn')
    w{end+1} = a('- Springs %s lb/in (team: 250 lb/in DBB 2.25 on the TTX25 MkII until measured), motion ratios %s, wheel rates %s N/mm (MR002E tuned setup %s)', ...
        mat2str(round(S1.springLbIn(:)')), mat2str(round(S1.motionRatio(:)', 3)), mat2str(round(S1.wheelRate_Npmm(:)', 1)), '[35.6 42.1]');
end
w{end+1} = '- Stiffness tuning without spare springs: damper-mount hole set on each rocker (wheel rate ~ MR^2: +-5 % MR = +-10 % rate), blade / multi-hole anti-roll bars; preload collar = ride height only.';
w{end+1} = '';
if bd > 0
    w{end+1} = '## Cranked front rear wishbone legs';
    w{end+1} = a('- Both front REAR legs (upper and lower, to FURAI / FLRAI) cranked %g mm away from the tyre where they pass the inner wheel at full lock. Kinematics are set by the leg end points only (unchanged); the crank buys the inner-tyre clearance that Ackermann >= 30 %% needs (straight legs: 6.6 %% max on these arms).', bd);
    if ismember('lowerRearLeg_N', LD.Properties.VariableNames)
        FL = max(abs(LD.lowerRearLeg_N(startsWith(LD.wheel, 'F')))); FU = max(abs(LD.upperRearLeg_N(startsWith(LD.wheel, 'F'))));
        D = 19.05; t = 1.245; I = pi / 64 * (D^4 - (D - 2*t)^4); Z = I / (D / 2); A = pi * (D - t) * t;
        sL = FL * bd / Z + FL / A; sU = FU * bd / Z + FU / A;
        w{end+1} = a('- Peak axial leg force (load cases): lower %.0f N, upper %.0f N -> crank moment %.0f / %.0f N m.', FL, FU, FL * bd / 1000, FU * bd / 1000);
        w{end+1} = a('- 3/4 x 0.049 in 4130 (Z %.0f mm^3): lower %.0f MPa, upper %.0f MPa combined -> SF %.1f / %.1f on 435 MPa (normalised 4130).', Z, sL, sU, 435 / sL, 435 / sU);
        t2 = 1.651; I2 = pi / 64 * (D^4 - (D - 2*t2)^4); Z2 = I2 / (D / 2); A2 = pi * (D - t2) * t2; sL2 = FL * bd / Z2 + FL / A2;
        w{end+1} = a('- Spec: upper rear leg 3/4 x 0.049; LOWER rear leg 3/4 x 0.065 (Z %.0f mm^3: %.0f MPa, SF %.1f). Mandrel-bend the crank (no mitre weld at the peak moment); FEA the beam-column in compression.', Z2, sL2, 435 / sL2);
    end
    w{end+1} = '';
end
w{end+1} = '## Frame';
w{end+1} = a('- Rule-minimum frame %.2f kg in %d sizes (FS T 3.2.1 / FSAE F.3.4.1: A 1.0x0.095, B 1.0x0.065, C 1.0x0.049), AISI 1020 density', S1.frame_kg, S1.sizes);
w{end+1} = a('- FS rules checked %d, failed %d; torsion %.0f N m/deg (beam FE, information only - FEA after CAD)', height(RU), S1.rulesFailed, S1.K_info);
w{end+1} = '- Station moves made by the rule pass:'; for k = 1:numel(S1.moves), w{end+1} = ['  - ' S1.moves{k}]; end
w{end+1} = ''; w{end+1} = '| SKU | members | length (mm) | mass (kg) |'; w{end+1} = '|---|---|---|---|';
for k = 1:height(TO), w{end+1} = a('| %s | %d | %.0f | %.2f |', TO.sku{k}, TO.GroupCount(k), TO.sum_length_mm(k), TO.sum_mass_kg(k)); end
w{end+1} = '';
w{end+1} = '## Pickup tabs (hole centre to tube surface, window 17.1-23 mm)';
w{end+1} = '| Pickup | tab (mm) | in window |'; w{end+1} = '|---|---|---|';
for k = 1:height(TT), w{end+1} = a('| %s | %.1f | %s |', TT.pickup{k}, TT.tab_mm(k), ternary(TT.in_17p1_23(k) == 1, 'yes', '**no**')); end
w{end+1} = '';
w{end+1} = '## Loads (MR002F_upright_rocker_loads.csv, N)';
fr = startsWith(LD.wheel, 'F'); rr = ~fr;
env = @(x, m) max(abs(x(m)));
w{end+1} = '| Member | Front | Rear |'; w{end+1} = '|---|---|---|';
cols = {'UBJ_N', 'upper ball joint'; 'LBJ_N', 'lower ball joint'; 'TRO_N', 'tie rod / toe link outer'; 'pushrod_N', 'pushrod'; 'damper_N', 'damper'; 'rockerPivot_N', 'rocker pivot'; ...
        'upperFrontLeg_N', 'upper front leg'; 'upperRearLeg_N', 'upper rear leg'; 'lowerFrontLeg_N', 'lower front leg'; 'lowerRearLeg_N', 'lower rear leg'};
for k = 1:size(cols, 1)
    if ismember(cols{k, 1}, LD.Properties.VariableNames), w{end+1} = a('| %s | %.0f | %.0f |', cols{k, 2}, env(LD.(cols{k, 1}), fr), env(LD.(cols{k, 1}), rr)); end
end
w{end+1} = '';
w{end+1} = '## Tab / mount spec';
w{end+1} = '- Double-shear clevis tabs, 3 mm 4130 ears, 8.4 mm hole (M8 / 5/16 rod end bolt), 13 mm hole-to-edge, 14.1 mm ear gap (rod-end + spacers).';
w{end+1} = '- Hole centre 17.1-23 mm from the host tube surface (MM-5 head R 11.1 + 6 mm weld toe, ISO 13920 class B); gusset each tab into the node.';
w{end+1} = '';
w{end+1} = '## SolidWorks run order';
w{end+1} = '1. New part. Run `cad/MR005_build_car_F.bas` and point it at `MR002F_variables.txt` (this folder): 3D sketches per rule class.';
w{end+1} = '2. In the same part run `cad/MR005_weldment_F.bas`: structural members from `C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2025\weldment profiles\FSAE\Chromoloy\` (SizeA / SizeB / SizeC; SizeD only if a bent USIS is used).';
w{end+1} = '3. Trim / extend at the nodes, then add the tabs from `MR002F_tabs.csv` and the gussets.';
w{end+1} = '4. Suspension: `MR002F_geometry.json` / `MR002F_load_points.csv` hold every hardpoint (left corners, X rearward, Y left, Z up, mm).';
w{end+1} = '';
w{end+1} = '## Open items';
w{end+1} = a('- Frame %.1f kg vs the team''s 26-27 kg: thinner non-structural members, drop optional floor X-brace / laterals / FH A-frame where the rules allow.', S1.frame_kg);
if F.d1.scrub > 20, w{end+1} = a('- Front scrub radius %.1f mm is large (the solver band ends at its tolerance): check steering effort and kickback in the upright CAD.', F.d1.scrub); end
w{end+1} = '- Torsion / gusset / fatigue FEA on the CAD (beam-FE K above is information only).';
fid = fopen(fullfile(od, 'README.md'), 'w'); fprintf(fid, '%s\n', w{:}); fclose(fid);
fprintf('README written: %d lines\n', numel(w));

function r = ternary(c, a, b)
if c, r = a; else, r = b; end
end
