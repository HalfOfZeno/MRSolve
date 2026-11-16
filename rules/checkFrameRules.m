function R = checkFrameRules(S, opts)
%CHECKFRAMERULES The SES / regulation layer for a tube frame (2 Nov 2026):
% every frame-geometry rule of Formula Student Rules 2027 V1.0 (DEFAULT since MR005,
% 4 Nov 2026; opts.ruleset 'FSAE2027' restores the FSAE 2027 V1.0 rows and cites) that the stations decide, plus
% the team's packaging limits, evaluated on the stations of
% chassis/frameStations.m. Each row cites its rule. Used two ways:
%   - as a HARD constraint inside optimizeFrameLayout (R.g <= 0 is feasible;
%     gate rows carry the design margin in opts.margin),
%   - as the compliance report for the CAD agent (R.table).
%
%   R = checkFrameRules(S)          R = checkFrameRules(S, opts)
%   opts.margin       design margins added to rule limits (struct, mm / deg):
%                     helmet 5 (the team's R205 = 55 mm clearance circle in the
%                     MR002E and MR003_REF Percy sketches), lean 0, braceAngle 0; 16 Nov 2026: skid (mm above the
%                     T 7.3.1 line, default 0), intakeSheet (mm under the CV 1.3.1 surface, default 0)
%   opts.tolerance    true (default): add the ISO 13920 class-B build tolerance (chassis/buildTolerance.m) to every gate /
%                     packaging row; pass then means 'passes with design margin + build tolerance'
%   opts.halfShaftMax_deg   static plan-view half-shaft angle limit: REPORT ONLY
%                     until the CV joint's articulation spec is known (default NaN)
%   opts.clear_mm     part-to-tube clearance (default 15: the arm-to-tube clearance
%                     the MR002 CAD iteration set, dev_mr002_design.m)
%   opts.hr           head-restraint mount: spanZ (bar spacing, default 190 =
%                     HR_Z2 - HR_Z1 of the MR002E CAD), padW (default 180 = PAD_W)
%   opts.tubes        tube table for the SES size check (sesTubeCheck)
%   opts.ruleset      'FS2027' (default; or S.ruleset) | 'FSAE2027'
%   opts.fast         true inside a search: no CAD-surface rows, no R.table (R.g / R.nFailed only)
%   opts.seatShell    mm the seat's lowest point sits below the Percy hip-circle bottom (default 0), FS T 4.6.1
%   opts.seatSISTube  true if a SIS-spec longitudinal tube passes under the seat's lowest point (waives FS T 4.6.1)
%   R.rows  struct array: name, rule, value, limit, sense ('>=' | '<=' | 'in'),
%           pass, kind ('gate' rule | 'pack' team packaging), note
%   R.g     one value per row, <= 0 when the row passes WITH its margin
%   R.table, R.allPass, R.nFailed
%
% Sources: FS_Rules_2027_v1.0 (T 2.8.6/8, T 2.9.1, T 3.2.1, T 3.9-T 3.12, T 3.15.1,
% T 3.17.7, T 3.20.1, T 4.1-T 4.3, T 4.6.1, T 5.5.5, T 5.7); FSAE switch: FSAE_Rules_2027_V1.pdf
% (F.5.6-F.5.9, F.6.4.4, T.2.6.1, T.2.8.6, T.2.8.7, V.1.2). Geometry follows the MR002E macro
% (MR002_build_car_D.bas) so the numbers match the CAD: on the MR002E stations
% this layer gives helmet clearance 54.5 mm (CAD report 55.0), brace angle
% 43.3 deg (42.8), brace depth 154 mm (152).
if nargin < 2 || isempty(opts), opts = struct(); end
m = getfield_or(opts, 'margin', struct());
mH = getfield_or(m, 'helmet', 5); mL = getfield_or(m, 'lean', 0); mB = getfield_or(m, 'braceAngle', 0);   % helmet +5: the team's 55 mm clearance circle (R205) in MR002E / MR003_REF.STEP
hsMax = getfield_or(opts, 'halfShaftMax_deg', NaN); clr = getfield_or(opts, 'clear_mm', 15);
hr = getfield_or(opts, 'hr', struct('spanZ', 190, 'padW', 180));
rs = upper(getfield_or(opts, 'ruleset', getfield_or(S, 'ruleset', 'FS2027'))); isFS = ~strcmp(rs, 'FSAE2027');
cite = @(fs, fsae) ternary(isFS, fs, fsae);       % rule cited (and limit used) for the active ruleset
r = S.tubeR; rows = struct('name', {}, 'rule', {}, 'value', {}, 'limit', {}, 'sense', {}, 'margin', {}, 'kind', {}, 'note', {});
add = @(rows, n, rule, val, lim, sense, mar, kind, note) [rows, struct('name', n, 'rule', rule, 'value', val, ...
    'limit', lim, 'sense', sense, 'margin', mar, 'kind', kind, 'note', note)];
hd = S.driver.head; hR = S.driver.headR;
lineDist = @(p, a, b) abs((b(1) - a(1)) * (p(2) - a(2)) - (b(2) - a(2)) * (p(1) - a(1))) / hypot(b(1) - a(1), b(2) - a(2));
% --- FS T 4.3.1 / F.5.6.4 helmet clearances (95th-percentile template, FS T 4.3.2-4 / F.5.6.5/6) -------
c1 = lineDist(hd, S.fh.topSurf, S.mh.topSurf) - hR;
rows = add(rows, 'Helmet to FH-top / MH-top line', cite('FS T 4.3.1.a', 'F.5.6.4.a'), c1, 50, '>=', mH, 'gate', 'top surfaces of the hoops; Percy head circle R150');
postTop = [S.post.x, S.post.zTop];
c2 = lineDist(hd, S.mh.topSurf, postTop) - hR;
rows = add(rows, 'Helmet to MH-top / brace-foot line', cite('FS T 4.3.1.b', 'F.5.6.4.b'), c2, 50, '>=', mH, 'gate', 'braces run rearward to the rear post top');
if isFS && postTop(1) < S.mh.topSurf(1)            % forward-running MH braces: FS T 4.3.1 third bullet replaces the line test
    rows = add(rows, 'Helmet forward of the MH rear surface (forward braces)', 'FS T 4.3.1.c', S.mh.topSurf(1) + r - (hd(1) + hR), 0, '>=', 0, 'gate', 'MH braces extend forwards');
end
% --- FS T 3.9 / F.5.8 Main Hoop ---------------------------------------------
rows = add(rows, 'Main Hoop lean above the USIS', cite('FS T 3.9.2', 'F.5.8.3.a'), S.mh.lean, 10, '<', mL, 'gate', 'rearward lean, whole hoop in one plane');
rows = add(rows, 'Main Hoop lean below the USIS (rearward)', cite('FS T 3.9.4', 'F.5.8.3.b'), S.mh.lean, 10, '<=', mL, 'gate', '');
if isFS   % FS 2027 has no Main Hoop width rule (the T 4.1 template and the engine bay set it)
    rows = add(rows, 'Main Hoop inside width at the base', 'FSAE F.5.8.4 (no FS rule)', 2 * (S.mh.y - r), 380, 'info', 0, 'info', 'FSAE >= 380 mm; FS 2027: none');
else
    rows = add(rows, 'Main Hoop inside width at the base', 'F.5.8.4', 2 * (S.mh.y - r), 380, '>=', 0, 'gate', '');
end
% --- FS T 3.11 / F.5.9 Main Hoop braces -------------------------------------
depth = (S.mh.topWs + r) - (S.mh.braceZ - S.mh.baseZ) / cosd(S.mh.lean);
rows = add(rows, 'MH brace attachment below the MH top', cite('FS T 3.11.3', 'F.5.9.4'), depth, 160, '<=', 0, 'gate', 'measured along the hoop');
rows = add(rows, 'MH braces on the lean side (rearward)', cite('FS T 3.11.2', 'F.5.9.3.b'), postTop(1) - S.mh.braceAt(1), 0, '>=', 0, 'gate', 'brace foot X minus attachment X');
hv = [sind(S.mh.lean), cosd(S.mh.lean)]; bv = postTop - S.mh.braceAt; bv = bv / norm(bv);
ang = acosd(abs(hv * bv'));
rows = add(rows, 'MH-to-brace included angle', cite('FS T 3.11.3 angle', 'F.5.9.5'), ang, 30, '>=', mB, 'gate', 'side view');
% --- FS T 2.8 / T 3.10 / T 3.12 (F.5.7 / F.6.3) Front Hoop / steering wheel ---
swFront = min(S.sw.top(1), S.sw.bot(1)) - S.sw.rimR;
gap = swFront - (S.fh.x + r);
rows = add(rows, 'FH rear surface to wheel rim front', cite('FS T 2.8.6', 'F.5.7.5'), gap, 250, '<=', 0, 'gate', 'horizontal, straight ahead');
rows = add(rows, 'Wheel rim behind the Front Hoop', 'packaging', gap, 0, '>=', 0, 'pack', 'the rim cannot sit inside the hoop tube');
rows = add(rows, 'FH top above the steering wheel top', cite('FS T 2.8.8', 'F.5.7.4'), S.fh.topSurf(2) - (S.sw.top(2) + S.sw.rimR), 0, '>=', 0, 'gate', '');
fhLean = getfield_or(S.fh, 'lean', 0);           % station model: FH legs vertical in side view (frameStations), lean 0 unless set
rows = add(rows, cite('FH, any part, angle from vertical (side view)', 'FH above the USIS, angle from vertical (side view)'), cite('FS T 3.10.3', 'F.5.7.6'), fhLean, 20, cite('<=', '<'), 0, 'gate', cite('FS: no part more than 20 deg', '2027 SES F.3.4 tab'));
rows = add(rows, 'FH rearward lean needing extra rearward braces', cite('FS T 3.12.4', 'F.6.3.5'), fhLean, 10, '<=', 0, 'gate', 'above 10 deg: rearward FHB to a triangulated node');
rows = add(rows, 'FH brace attachment below the FH top', cite('FS T 3.12.2', 'F.6.3.4'), S.fh.topSurf(2) - S.fh.braceZ, 50, '<=', 0, 'gate', 'FH top surface to the brace centreline (conservative)');
% --- FS T 3.15.1 / F.6.4.4 Upper SIS zone (reported as the allowed centreline band) -------
if isFS   % FS: member completely 240..320 above the lowest inside chassis point (= LSIS top surface)
    lo = S.sisLoZ + r + 240 + r; hi = S.sisLoZ + r + 320 - r;
    rows = add(rows, 'USIS centreline band (low)', 'FS T 3.15.1', lo, NaN, 'info', 0, 'info', sprintf('tube completely 240..320 above the LSIS top -> centreline %.1f..%.1f', lo, hi));
    if isfield(S, 'usisZ'), rows = add(rows, 'USIS centreline inside the FS band', 'FS T 3.15.1', S.usisZ, [lo hi], 'in', 0, 'gate', 'lowest USIS centreline'); end
else
    lo = S.sisLoZ - r + 290 - r; hi = S.sisLoZ - r + 345 - r;
    rows = add(rows, 'USIS centreline band (low)', 'F.6.4.4.b', lo, NaN, 'info', 0, 'info', sprintf('top edge 290..345 above the LSIS bottom -> centreline %.1f..%.1f', lo, hi));
end
% --- FS T 5 / T.2 driver restraint ------------------------------------------
% 5 Nov 2026: the belt runs from the TOP of the shoulders ("from the driver's shoulders rearwards") over the bar, i.e. the
% upper common tangent of the Percy shoulder circle (D200, FS T 4.3.2 template) and the bar - not shoulder centre to bar
% centre, which read +3.0 deg on MR002F where the strap line is -20.2 deg
shC = S.harness - S.driver.sh; dC = norm(shC); rSh = 100; rBar = getfield_or(S, 'tubeR', 12.7);
shAng = atan2d(shC(2), shC(1)) - asind((rSh - rBar) / dC);
rows = add(rows, 'Shoulder belt angle (above +, below -)', cite('FS T 5.5.5', 'T.2.6.1'), shAng, [-20 10], 'in', 0, 'gate', sprintf('strap = upper tangent shoulder circle R%g -> bar (centre-to-centre %.1f deg)', rSh, atan2d(shC(2), shC(1))));
nrm = [cosd(S.mh.lean), -sind(S.mh.lean)];                               % hoop-plane normal (forward)
dHoop = abs((hd - [S.mh.x, S.mh.baseZ]) * nrm');                            % head centre to the hoop centreline plane
% backing plate for the pad: FS T 5.7.3 890 N (FSAE T.2.8.5.a 900 N) rearward at any point, plate
% simply supported on the two HR bars, 6061-T6 non-welded yield 240 MPa
% (FSAE F.3.5.3.b value; FS T 3.2.4 lists steel only - aluminium per its material documentation) - the
% thickness the rule load needs: M = F L / 4, sigma = 6 M / (b t^2) <= Sy
Fhr = cite(890, 900); tPad = cite(40, 38);                                   % FS T 5.7.2 pad >= 40 mm (FSAE T.2.8.7.b 38)
tPlate = sqrt(6 * (Fhr * hr.spanZ / 4) / (hr.padW * 240));
hrRoom = dHoop - hR - r - tPad - tPlate;                                     % pad + plate between helmet and hoop bars
rows = add(rows, sprintf('Room for HR pad %.0f mm + %.1f mm plate', tPad, tPlate), cite('FS T 5.7.2/T 5.7.3', 'T.2.8.5/T.2.8.7.b'), hrRoom, 0, '>=', 0, 'gate', sprintf('pad on the MH bars; plate sized for the %.0f N rearward load', Fhr));
rows = add(rows, 'Helmet to HR pad face', cite('FS T 5.7.2', 'T.2.8.6.a'), hrRoom, 25, 'info', 0, 'info', 'any room above 0 is closed with a thicker pad / spacer to <= 25 mm');
if isFS, rows = add(rows, 'HR pad >= 150 x 150 mm, helmet contact >= 50 mm from any pad edge', 'FS T 5.7.2', hr.padW, 150, 'info', 0, 'info', 'CAD requirement (pad width shown)'); end
% --- FS T 4.6.1 / T 4.2.3 (T.1.3) driver protection ----------------------------
if isFS   % FS T 4.6.1: seat lowest point not below the UPPER face of the lowest SIS member (unless a SIS-spec tube runs under it)
    lowB = S.sisLoZ + r; seatLow = S.driver.hip(2) - 100 - getfield_or(opts, 'seatShell', 0);
    if getfield_or(opts, 'seatSISTube', false)
        rows = add(rows, 'Seat lowest point vs upper face of the lower SIS', 'FS T 4.6.1', seatLow - lowB, 0, 'info', 0, 'info', 'waived: SIS-spec longitudinal tube under the seat');
    else
        rows = add(rows, 'Seat lowest point vs upper face of the lower SIS', 'FS T 4.6.1', seatLow - lowB, 0, '>=', 0, 'gate', 'side view; hip-circle bottom - opts.seatShell as the seat''s lowest point');
    end
else
    lowB = S.sisLoZ - r;                                                    % bottom of the lower SIS (lowest major-structure surface)
    rows = add(rows, 'Hips inside the major structure (hip circle bottom)', 'T.1.3.1', S.driver.hip(2) - 100 - lowB, 0, '>=', 0, 'gate', 'side view, 200 mm hip circle');
end
fhbZ = @(x) S.bh.z1 + (S.fh.braceZ - S.bh.z1) * (x - S.bh.x) / (S.fh.x - S.bh.x);   % front hoop brace, the top structural tube ahead of the FH
kneeTop = S.driver.knee(2) + 75; toe = S.driver.toe;
rows = add(rows, 'Knee below the structural tubing ahead of the FH', cite('FS T 4.2.3', 'T.1.3.2'), fhbZ(S.driver.knee(1)) - r - kneeTop, 0, '>=', 0, 'gate', 'knee circle R75 vs the FH brace');
rows = add(rows, 'Toes below the structural tubing', cite('FS T 4.2.3', 'T.1.3.2'), fhbZ(toe(1)) - r - toe(2), 0, '>=', 0, 'gate', '');
zLo = @(x) S.bh.z0 + (S.fh.baseZ - S.bh.z0) * (x - S.bh.x) / (S.fh.x - S.bh.x);
rows = add(rows, 'Heel above the lower front-bulkhead support', 'packaging', S.driver.foot(2) - (zLo(S.driver.foot(1)) + r), 0, '>=', 0, 'pack', 'the foot cannot sit inside the tube (STEP heel point)');
rows = add(rows, 'Feet behind the front bulkhead', 'packaging', toe(1) - (S.bh.x + r), 0, '>=', 0, 'pack', '');
if isfield(S, 'pedalEnv')
    if isFS   % FS T 3.20.1: behind the rearmost bulkhead plane AND >= 25 mm behind the AIP (AIP rear face = bulkhead front face)
        rows = add(rows, 'Pedal box + master cylinders (envelope) behind the bulkhead rear plane and 25 mm behind the AIP', 'FS T 3.20.1', ...
            S.pedalEnv(1, 1) - max(S.bh.x + r, S.bh.x - r + 25), 0, '>=', 0, 'gate', 'team pedal box 240 x 330 x 230 + 20 mm envelope, pads at the Percy toe');
    else
        rows = add(rows, 'Pedal box + master cylinders (envelope) behind the front-bulkhead structure', 'F.8.6.3 / FS T 3.20.1', S.pedalEnv(1, 1) - (S.bh.x + r), 25, '>=', 0, 'gate', 'team pedal box 240 x 330 x 230 + 20 mm envelope, pads at the Percy toe');
    end
end
% --- FS Rules 2027 (FS Alpe Adria, user 3 Nov 2026): rows that differ from / add to FSAE 2027 ----------------------------
rows = add(rows, 'Percy hip centre to pedal face (toe point until the pedal box)', 'FS T 4.3.4', norm(toe - S.driver.hip), 915, 'info', 0, 'info', 'gate once the pedal-box face is known');
rows = add(rows, 'FH bracing: 2 straight tubes >= 100 mm apart at the FH (side view)', 'FS T 3.12.1', NaN, 100, 'info', 0, 'info', 'CAD requirement');
rows = add(rows, 'No primary structure > 30 mm below the roll-hoop ends', 'FS T 3.8.3', NaN, 30, 'info', 0, 'info', 'CAD requirement');
rows = add(rows, 'MH bends above the SIS braced to a MH-bracing-support node', 'FS T 3.9.3', NaN, NaN, 'info', 0, 'info', 'CAD requirement');
if isFS
    rows = add(rows, 'Upper FBHS <= 50 mm below the bulkhead top and <= 50 mm below the USIS at the FH', 'FS T 3.14.1', NaN, 50, 'info', 0, 'info', 'CAD requirement; > 100 mm above the USIS needs triangulation to the MH');
    rows = add(rows, 'Bent / multi-piece primary member (not a roll hoop) supported at max deviation', 'FS T 3.2.6', NaN, 30, 'info', 0, 'info', 'CAD requirement: support tube same size, <= 30 deg from the plane, to a node');
    rows = add(rows, 'Shoulder-harness mounting points 180..230 mm apart', 'FS T 5.5.4', NaN, [180 230], 'info', 0, 'info', 'CAD requirement');
end
% --- FS T 2.9.1 / V.1.2 wheelbase ------------------------------------------
rows = add(rows, 'Wheelbase', cite('FS T 2.9.1', 'V.1.2'), S.L, 1525, '>=', 0, 'gate', '');
% --- team packaging limits --------------------------------------------------
rows = add(rows, 'Chain wrap on the 13T sprocket', 'packaging', S.chain.wrap, 120, '>=', 0, 'pack', 'roller-chain practice: >= 120 deg on the small sprocket');
rows = add(rows, 'Sprocket ODs clear', 'packaging', S.chain.C - (S.chain.odF + S.chain.odR) / 2, clr, '>=', 0, 'pack', 'OD = p (0.6 + cot(180/z))');
rows = add(rows, 'Chain centre distance (max)', 'packaging', S.chain.C, 80 * S.chain.pitch, '<=', 0, 'pack', '80 pitches (roller-chain practice)');
if isfinite(hsMax), sns = '<='; else, sns = 'info'; end
rows = add(rows, 'Half-shaft static plan angle', 'packaging', S.halfShaft.planAngle, hsMax, sns, 0, 'info', 'report only until the CV joint spec is known');
rows = add(rows, 'Half shaft clear of the engine box', 'packaging', S.halfShaft.engineClear, clr, '>=', 0, 'pack', 'at the engine-box side');
rows = add(rows, 'Engine box ahead of the rear post', 'packaging', S.post.x - r - S.engine.box(1, 2), clr, '>=', 0, 'pack', '');
% --- engine and differential clearance / access (team CAD envelope + 15 mm) ---
eb = S.engine.box; eHalf = max(abs(eb(2, :))); inX = @(x) x >= eb(1, 1) - clr - r && x <= eb(1, 2) + clr + r;
useCAD = isfield(S, 'engineCAD') && S.engineCAD;                  % the CAD-surface rows below replace the box rows
if ~useCAD, rows = add(rows, 'Engine to Main Hoop legs / rear rails (lateral)', 'packaging', (S.mh.y - r) - eHalf, clr, '>=', 0, 'pack', 'drop-out path: engine lowers between the legs / rails'); end
if ~useCAD && inX(S.harness(1))
    rows = add(rows, 'Shoulder-harness bar above the engine', 'packaging', (S.harness(2) - r) - eb(3, 2), clr, '>=', 0, 'pack', 'harness bar crosses the engine bay');
end
if inX(S.mhX(S.sisLoZ))
    rows = add(rows, 'MH base lateral crosses the engine bay', 'packaging', S.mhX(S.sisLoZ), NaN, 'info', 0, 'info', ...
        cite('CAD: omit the Main Hoop base lateral (lower rails carry it) or make it bolted (FS T 3.16: 30 kN, 2 x M8 8.8 per point) - it lies under the engine', ...
        'CAD: omit the Main Hoop base lateral (lower rails carry it, F.6.6) or make it bolted (F.5.12) - it lies under the engine'));
end
odR = S.chain.odR; sprX = [S.diff.x - odR / 2, S.diff.x + odR / 2];
if sprX(2) + clr >= S.post.x - r
    rows = add(rows, 'Diff sprocket above the rear-post lower lateral', 'packaging', (S.diff.z - odR / 2) - (S.sisLoZ + r), clr, '>=', 0, 'pack', sprintf('%dT OD %.0f mm', S.chain.zR, odR));
end
rows = add(rows, 'Diff output joints inside the rear rails', 'packaging', (S.post.y - r) - (abs(S.diff.y) + S.diff.half), clr, '>=', 0, 'pack', 'Drexler output flanges (DIFF_HALF)');
rows = add(rows, 'Diff sprocket above the ground', 'packaging', S.diff.z - odR / 2, NaN, 'info', 0, 'info', 'static');
% --- engine pose (16 Nov 2026, Step 6 part 3) ---------------------------------------------------------------------------
if isfield(S, 'enginePose') && getfield_or(opts, 'fast', false)
    % cheap stand-ins in the FAST layer (the full layer has the CAD-surface rows): the posed engine box top under the
    % harness bar where the bar crosses the box, and the head / intake flange rise (the stopgap runners leave from Z 600)
    hx = S.harness(1);
    if hx >= S.engine.box(1, 1) - r && hx <= S.engine.box(1, 2) + r
        rows = add(rows, 'Engine box top under the harness bar (fast stand-in)', 'packaging', (S.harness(2) - r) - S.engine.box(3, 2) + ...
            (B_harnessBoxSlack()), clr, '>=', 0, 'pack', 'box check + 11.9 mm (box vs CAD surface at the bar, MR002E)');
    end
    ieF = lower(getfield_or(opts, 'ieEnvelopes', 'revB'));
    if strcmp(ieF, 'revb') && getfield_or(opts, 'engineEnvelopes', true)
        % 16 Nov 2026: rev B - the measured runners (max 270 mm) and the plenum hull against the shoulder-harness bar
        softF = getfield_or(getfield_or(opts, 'ie', struct()), 'soft', {});
        EVf = ieEnvelopesRevB(S, getfield_or(opts, 'ie', struct())); EVf = EVf(strcmp({EVf.kind}, 'intake') & ~ismember({EVf.name}, softF) & ...
            (contains({EVf.name}, 'runner') | contains({EVf.name}, 'plenum')));
        a0 = [S.harness(1), -S.mh.y, S.harness(2)]; ab = [0, 2 * S.mh.y, 0]; dmin = inf;
        for j = 1:numel(EVf)
            Pf = EVf(j).P; t = min(max(((Pf - a0) * ab') / (ab * ab'), 0), 1);
            dmin = min(dmin, min(sqrt(sum((Pf - (a0 + t .* ab)) .^ 2, 2))) - r - EVf(j).r);
        end
        rows = add(rows, 'Intake envelope (rev B) to the shoulder-harness bar (fast stand-in)', 'packaging', dmin, 15, '>=', 0, 'pack', ...
            'the full layer checks every tube');
    end
    if strcmp(ieF, 'reva') && getfield_or(opts, 'engineEnvelopes', true)
        % 16 Nov 2026: the rev A runners / plenum against the shoulder-harness bar - rev A's 'main fight' - so the search sees
        % it (the full layer checks every tube): the bar as a straight lateral at the harness height between the MH legs
        ieo = getfield_or(opts, 'ie', struct()); ieo.step = 25; EVf = ieEnvelopes(S, ieo);
        softF = getfield_or(ieo, 'soft', {'INT_FILTER_A', 'INT_FILTER_B', 'INT_ACCESS_CV173'});
        inF = EVf(strcmp({EVf.kind}, 'intake') & [EVf.clrStruct] > 0 & ~ismember({EVf.name}, softF)); Pf = vertcat(inF.P);
        a0 = [S.harness(1), -S.mh.y, S.harness(2)]; ab = [0, 2 * S.mh.y, 0]; t = min(max(((Pf - a0) * ab') / (ab * ab'), 0), 1);
        rows = add(rows, 'Intake envelope (rev A) to the shoulder-harness bar (fast stand-in)', 'packaging', ...
            min(sqrt(sum((Pf - (a0 + t .* ab)) .^ 2, 2))) - r, 15, '>=', 0, 'pack', 'the full layer checks every tube');
    end
end
if isfield(S, 'enginePose')
    thMax = getfield_or(opts, 'enginePitchMax_deg', 10);
    rows = add(rows, 'Engine pitch inside the oil-pickup range', 'packaging', abs(S.enginePose.th_deg), thMax, '<=', 0, 'pack', ...
        sprintf('|pitch| <= %g deg: PLACEHOLDER until the CBR600RR wet-sump pickup limit is known', thMax));
    % FS T 7.3.1: an engine / sump below the line from the lowest point of the main hoop to the lowest triangulated
    % member behind it needs a skid structure - team choice: no skid, so the engine stays above the line
    xa = S.mhX(S.sisLoZ); za = S.sisLoZ - r; xb = S.post.x; zb = S.sisLoZ - r;
    zl = @(x) za + (zb - za) * (x - xa) / max(xb - xa, 1);
    if getfield_or(opts, 'fast', false), EP = [S.engine.box(1, [1 2 1 2])', zeros(4, 1), S.engine.box(3, [1 1 2 2])']; else, EP = partGeometry(S, 'engine'); end
    if ~isempty(EP)
        sel = EP(:, 1) >= xa & EP(:, 1) <= xb; mSk = Inf; if any(sel), mSk = min(EP(sel, 3) - zl(EP(sel, 1))); end
        rows = add(rows, 'Engine above the T 7.3.1 skid line (MH base -> rear post bottom)', 'FS T 7.3.1', mSk, 0, '>=', getfield_or(getfield_or(opts, 'margin', struct()), 'skid', 0), 'pack', ...
            'below it the car needs a skid structure (team choice: none)');
    end
end
% --- engine / diff CAD surfaces vs every frame member of the beam model (team STEP, chassis/partGeometry.m) -----------
% opts.fast (MR005, 4 Nov 2026): inside a search skip the CAD-surface rows (a beam model + point-cloud distances, ~1 s of
% the ~1.1 s per call) and the table - the station search re-checks its pick with the full layer
fast = getfield_or(opts, 'fast', false);
if fast, EG = []; DG = []; else, EG = partGeometry(S, 'engine'); DG = partGeometry(S, 'diff'); end
if ~isempty(EG)
    T = frameTorsionFE(S); [ce, me] = cloudClear(EG, T); [cd, md] = cloudClear(DG, T);
    rows = add(rows, sprintf('Engine (CAD) to nearest frame tube: %s', me), 'packaging', ce, clr, '>=', 0, 'pack', 'CBR600RR_2006.STEP surface vs tube surfaces');
    if ~isempty(DG), rows = add(rows, sprintf('Diff (CAD) to nearest frame tube: %s', md), 'packaging', cd, clr, '>=', 0, 'pack', 'DVT-DIFF-A-1.STEP vs tube surfaces'); end
    % 16 Nov 2026: STOPGAP intake / exhaust envelopes riding with the engine pose (chassis/engineEnvelopes: assumptions
    % in its header; the intent chat's envelopes replace them) - capsules vs every frame tube, the exhaust vs the half
    % shafts, the muffler outlet inside CV 3.1.2, the intake under the CV 1.3.1 surface (MH top -> tyres)
    ieMode = lower(getfield_or(opts, 'ieEnvelopes', 'revB')); if ~getfield_or(opts, 'engineEnvelopes', true), ieMode = 'none'; end
    if strcmp(ieMode, 'stopgap')                     % reproduces the 16 Nov stopgap runs (opts.ieEnvelopes = 'stopgap')
        EV = engineEnvelopes(S);
        for kind = {'intake', 'exhaust'}
            ek = EV(strcmp({EV.kind}, kind{1})); best = inf; who = ''; req = 0;
            for j = 1:numel(ek)
                [cj, mj] = cloudClear(ek(j).P, T); cj = cj - ek(j).r;
                if cj - ek(j).clr < best - req, best = cj; who = sprintf('%s / %s', ek(j).name, mj); req = ek(j).clr; end
            end
            if ~isempty(ek)
                rows = add(rows, sprintf('%s envelope (STOPGAP) to nearest frame tube: %s', [upper(kind{1}(1)) kind{1}(2:end)], who), ...
                    'packaging', best, req, '>=', 0, 'pack', 'chassis/engineEnvelopes assumptions until the intent chat delivers');
            end
        end
        ex = EV(strcmp({EV.kind}, 'exhaust'));
        Pall = vertcat(ex.P); rAll = cell2mat(arrayfun(@(e) e.r * ones(size(e.P, 1), 1), ex', 'UniformOutput', false));
        hsY = B_rearWheelY(S); hsMin = inf;
        for sd = [-1 1]
            a0 = [S.diff.x, sd * S.diff.half, S.diff.z]; b0 = [S.L, sd * hsY, S.diff.z];
            ab = b0 - a0; t = min(max(((Pall - a0) * ab') / (ab * ab'), 0), 1);
            dd = sqrt(sum((Pall - (a0 + t .* ab)) .^ 2, 2)) - rAll - 15;                    % half shaft + boot ~ r 15
            hsMin = min(hsMin, min(dd));
        end
        rows = add(rows, 'Exhaust envelope (STOPGAP) to the half shafts', 'packaging', hsMin, 25, '>=', 0, 'pack', 'heat on the CV boots');
        mu = ex(strcmp({ex.name}, 'muffler')); out = mu.P(end, :);
        rows = add(rows, 'Exhaust outlet behind the rear axle (STOPGAP muffler)', 'FS CV 3.1.2', out(1) + mu.r - S.L, 450, '<=', 0, 'gate', '<= 450 mm behind the rear-axle centreline');
        rows = add(rows, 'Exhaust outlet height (STOPGAP muffler)', 'FS CV 3.1.2', out(3), 600, '<=', 0, 'gate', '<= 600 mm above the ground');
        in_ = EV(strcmp({EV.kind}, 'intake')); PI = vertcat(in_.P);
        rI = cell2mat(arrayfun(@(e) e.r * ones(size(e.P, 1), 1), in_', 'UniformOutput', false));
        xT = S.mh.topSurf(1); zT = S.mh.topSurf(2); zSheet = zT - 2.48 * (PI(:, 1) - xT);  % MR002F plan sheet: 1131 / 1000 / 869 at X 1500 / 1550 / 1600
        rows = add(rows, 'Intake envelope (STOPGAP) under the CV 1.3.1 surface (MH top -> tyres)', 'FS CV 1.3.1', ...
            min(zSheet(PI(:, 1) > xT) - (PI(PI(:, 1) > xT, 3) + rI(PI(:, 1) > xT))), 0, '>=', getfield_or(getfield_or(opts, 'margin', struct()), 'intakeSheet', 0), 'gate', 'centreline section of the surface, MR002F plan values');
    elseif strcmp(ieMode, 'revb')
        % 16 Nov 2026 (default): the intake / exhaust chat's REV B (MR003/MR003_intake_exhaust_envelopes_revB.md), measured
        % on the engine solid: capsule chains + the plenum hull (chassis/ieEnvelopesRevB, data/car/MR003/
        % MR003_ie_capsules_revB.csv), 'deliver' rows enforced (opts.ie.soft lists names reported instead), riding with the
        % engine pose (engine-fixed) or the rear post (the frame-hung R2 tail and muffler)
        EV = ieEnvelopesRevB(S, getfield_or(opts, 'ie', struct())); mgn = getfield_or(opts, 'margin', struct());   % opts.ie.file / .include reach the loader (rev C default)
        soft = getfield_or(getfield_or(opts, 'ie', struct()), 'soft', {});
        isSoft = ismember({EV.name}, soft);
        grp = {'intake', 'engine', 'Intake envelope (rev B)'; 'exhaust', 'engine', 'Exhaust envelope (rev B, engine-fixed)'; ...
               'exhaust', 'frame', 'Exhaust envelope (rev B, frame-hung R2)'};
        for g = 1:size(grp, 1)
            for hardRow = [true false]
                ek = EV(strcmp({EV.kind}, grp{g, 1}) & strcmp({EV.rides}, grp{g, 2}) & (isSoft ~= hardRow));
                best = inf; who = ''; req = 15;
                for j = 1:numel(ek)
                    [cj, mj] = cloudClear(ek(j).P, T); cj = cj - ek(j).r;
                    if cj - ek(j).clr < best - req, best = cj; who = sprintf('%s / %s', ek(j).name, mj); req = ek(j).clr; end
                end
                if isempty(ek), continue, end
                if hardRow
                    rows = add(rows, sprintf('%s to nearest frame tube: %s', grp{g, 3}, who), 'packaging', best, req, '>=', 0, 'pack', ...
                        'rev B capsules vs the beam-model tubes (the head-restraint support is not in the model: CAD check)');
                else
                    rows = add(rows, sprintf('%s (soft) to nearest frame tube: %s', grp{g, 3}, who), 'packaging', best, NaN, 'info', 0, 'info', ...
                        sprintf('needs >= %g + tolerance; reported, not gated', req));
                end
            end
        end
        ex = EV(strcmp({EV.kind}, 'exhaust'));
        if ~isempty(ex)
            Pall = vertcat(ex.P); rAll = cell2mat(arrayfun(@(e) e.r * ones(size(e.P, 1), 1), ex', 'UniformOutput', false));
            yW = B_rearWheelY(S); zW = getfield_or(S, 'rearWheelZ', 255); trv = getfield_or(opts, 'travel_mm', [-30 30]); hsMin = inf;
            for sd = [-1 1]
                for dzT = linspace(trv(1), trv(2), 5)
                    a0 = [S.diff.x, sd * S.diff.half, S.diff.z]; b0 = [S.L, sd * yW, zW + dzT];
                    ab = b0 - a0; L2 = ab * ab'; t = min(max(((Pall - a0) * ab') / L2, 0), 1);
                    dd = sqrt(sum((Pall - (a0 + t .* ab)) .^ 2, 2)) - rAll; sL = t * sqrt(L2);
                    rad = 15 + 30 * (sL < 90 | sL > sqrt(L2) - 90);
                    hsMin = min(hsMin, min(dd - rad));
                end
            end
            rows = add(rows, 'Exhaust envelope (rev B) to the half shafts and CV boots (heat, shielded)', 'packaging', hsMin, 25, '>=', 0, 'pack', ...
                sprintf('swept over %s mm of wheel travel; boot r 45 / shaft r 15 ASSUMED until the CV joint is chosen', mat2str(trv)));
        end
        ou = EV(contains({EV.name}, 'outlet'));
        if ~isempty(ou)
            po = ou(1).P(end, :);
            rows = add(rows, 'Exhaust outlet behind the rear axle (rev B R2)', 'FS CV 3.1.2', po(1) - S.L, 450, '<=', 0, 'gate', '<= 450 mm behind the rear-axle centreline');
            rows = add(rows, 'Exhaust outlet height (rev B R2)', 'FS CV 3.1.2', po(3) + ou(1).r, 600, '<=', 0, 'gate', '<= 600 mm above the ground (pipe top)');
        end
        inE = EV(strcmp({EV.kind}, 'intake') & ~isSoft);
        if ~isempty(inE)
            SE = surfaceEnvelope(S, getfield_or(opts, 'surfaceEnvelope', struct()));
            dm = arrayfun(@(e) min(SE.dist(e.P)) - e.r, inE); [dmin, iw] = min(dm);
            rows = add(rows, sprintf('Intake envelope (rev B) inside the T 1.1.18 surface envelope: %s', inE(iw).name), 'FS CV 1.3.1', dmin, 0, '>=', ...
                getfield_or(mgn, 'intakeSheet', 0), 'gate', 'convex hull of the MH top, FH top, bulkhead top, rear-post top and the tyre outer edges (rules/surfaceEnvelope)');
            zmin = min(arrayfun(@(e) min(e.P(:, 3)) - e.r, inE));
            rows = add(rows, 'Intake envelope (rev B) >= 350 mm above the ground', 'FS CV 1.3.2', zmin, 350, '>=', 0, 'pack', 'below 350 mm the intake needs T 3.15 impact protection');
        end
        rows = add(rows, 'Exhaust to fuel system (CV 2.2.3) and throttle cable (CV 1.5.5): 50 mm', 'FS CV 2.2.3', NaN, 50, 'info', 0, 'info', ...
            'rev B: the fuel tank must sit at X <= 1138 (engine frame X <= -389) wherever it is below Z 503 - tank geometry is a CAD check');
    elseif strcmp(ieMode, 'reva')
        % 16 Nov 2026 (default): the intake / exhaust intent chat's rev A boxes (chassis/ieEnvelopes; PLACEHOLDER engine
        % anchors +-50 mm until rev B), with the clearance classes of its CSV: structure 15, heat behind a shield 25 (bare
        % 250), the outlet inside CV 3.1.2, every intake part inside the T 1.1.18 surface envelope (CV 1.3.1) and >= 350 mm
        % up (CV 1.3.2), and the route-R1 coupling (inboard CV >= ~150 mm, tailpipe ground clearance at full jounce)
        EV = ieEnvelopes(S, getfield_or(opts, 'ie', struct())); mgn = getfield_or(opts, 'margin', struct());
        % SOFT boxes are reported as info rows, not gated: the filter (rev A asks MRSolve to pick variant A or B by the
        % surface envelope; both are placeholders) and the frame-hung exhaust, whose clearances to the rear frame are a
        % member-logic item the station search cannot move (the boxes ride on the rear axle like the rear post)
        soft = getfield_or(getfield_or(opts, 'ie', struct()), 'soft', {'INT_FILTER_A', 'INT_FILTER_B', 'INT_ACCESS_CV173', ...
            'EXH_TAIL_RUN', 'EXH_MUFFLER_T', 'EXH_OUTLET', 'EXH_MUFFLER_R2'});
        isSoft = ismember({EV.name}, soft);
        grp = {'intake', 'engine', 'Intake envelope (rev A)'; 'exhaust', 'engine', 'Exhaust envelope (rev A, engine-fixed)'; ...
               'exhaust', 'car_ra', 'Exhaust envelope (rev A, frame-hung)'};
        for g = 1:size(grp, 1)
            for hardRow = [true false]
                ek = EV(strcmp({EV.kind}, grp{g, 1}) & strcmp({EV.frame}, grp{g, 2}) & [EV.clrStruct] > 0 & (isSoft ~= hardRow));
                best = inf; who = ''; req = 15;
                for j = 1:numel(ek)
                    [cj, mj] = cloudClear(ek(j).P, T);
                    if cj - ek(j).clrStruct < best - req, best = cj; who = sprintf('%s / %s', ek(j).name, mj); req = ek(j).clrStruct; end
                end
                if isempty(ek), continue, end
                if hardRow
                    rows = add(rows, sprintf('%s to nearest frame tube: %s', grp{g, 3}, who), 'packaging', best, req, '>=', 0, 'pack', ...
                        'rev A boxes vs the beam-model tubes (the head-restraint support is not in the model: CAD check)');
                else
                    rows = add(rows, sprintf('%s (soft) to nearest frame tube: %s', grp{g, 3}, who), 'packaging', best, NaN, 'info', 0, 'info', ...
                        sprintf('needs >= %g + tolerance; not gated (rev A placeholder / frame-topology item)', req));
                end
            end
        end
        ex = EV(strcmp({EV.kind}, 'exhaust')); Pall = vertcat(ex.P);
        yW = B_rearWheelY(S); zW = getfield_or(S, 'rearWheelZ', 255); trv = getfield_or(opts, 'travel_mm', [-30 30]); hsMin = inf;
        for sd = [-1 1]
            for dzT = linspace(trv(1), trv(2), 5)                       % the shaft swept with the wheel travel
                a0 = [S.diff.x, sd * S.diff.half, S.diff.z]; b0 = [S.L, sd * yW, zW + dzT];
                ab = b0 - a0; L2 = ab * ab'; t = min(max(((Pall - a0) * ab') / L2, 0), 1);
                dd = sqrt(sum((Pall - (a0 + t .* ab)) .^ 2, 2)); sL = t * sqrt(L2);
                rad = 15 + 30 * (sL < 90 | sL > sqrt(L2) - 90);        % shaft r 15; CV boots r 45 within 90 mm of each joint (ASSUMED)
                hsMin = min(hsMin, min(dd - rad));
            end
        end
        rows = add(rows, 'Exhaust envelope (rev A) to the half shafts and CV boots (heat, shielded)', 'packaging', hsMin, 25, '>=', 0, 'pack', ...
            sprintf('swept over %s mm of wheel travel; boot r 45 / shaft r 15 ASSUMED until the CV joint is chosen; a bare pipe needs 250', mat2str(trv)));
        ou = EV(strcmp({EV.name}, 'EXH_OUTLET'));
        if ~isempty(ou)
            rows = add(rows, 'Exhaust outlet behind the rear axle (rev A)', 'FS CV 3.1.2', max(ou.corners(:, 1)) - S.L, 450, '<=', 0, 'gate', '<= 450 mm behind the rear-axle centreline');
            rows = add(rows, 'Exhaust outlet height (rev A)', 'FS CV 3.1.2', max(ou.corners(:, 3)), 600, '<=', 0, 'gate', '<= 600 mm above the ground');
        end
        inE = EV(strcmp({EV.kind}, 'intake') & [EV.surface] & ~isSoft);
        inS = EV(strcmp({EV.kind}, 'intake') & [EV.surface] & isSoft);
        if ~isempty(inE) || ~isempty(inS), SE = surfaceEnvelope(S, getfield_or(opts, 'surfaceEnvelope', struct())); end
        if ~isempty(inS)
            ds = arrayfun(@(e) min(SE.dist(e.P)), inS); [dsm, isw] = min(ds);
            rows = add(rows, sprintf('Intake envelope (rev A, soft) inside the T 1.1.18 surface envelope: %s', inS(isw).name), 'FS CV 1.3.1', dsm, NaN, 'info', 0, 'info', ...
                'not gated: the filter variant / position is the intake chat''s rev B choice (rev A: keep the variant that passes)');
        end
        if ~isempty(inE)
            dm = arrayfun(@(e) min(SE.dist(e.P)), inE); [dmin, iw] = min(dm);
            rows = add(rows, sprintf('Intake envelope (rev A) inside the T 1.1.18 surface envelope: %s', inE(iw).name), 'FS CV 1.3.1', dmin, 0, '>=', ...
                getfield_or(mgn, 'intakeSheet', 0), 'gate', 'convex hull of the MH top, FH top, bulkhead top, rear-post top and the tyre outer edges (rules/surfaceEnvelope)');
            zmin = min(arrayfun(@(e) min(e.P(:, 3)), inE));
            rows = add(rows, 'Intake envelope (rev A) >= 350 mm above the ground', 'FS CV 1.3.2', zmin, 350, '>=', 0, 'pack', 'below 350 mm the intake needs T 3.15 impact protection');
        end
        tl = EV(strcmp({EV.name}, 'EXH_TAIL_RUN'));
        if ~isempty(tl)
            rows = add(rows, 'Exhaust tailpipe ground clearance at full jounce (rev A route R1)', 'FS T 2.2.1', min(tl.P(:, 3)) - trv(2), 30, '>=', 0, 'pack', 'static ride height minus the jounce travel');
            rows = add(rows, 'Diff output (inboard CV) height for the rev A route R1 (tailpipe under the half shaft)', 'packaging', S.diff.z, 150, '>=', 0, 'pack', 'rev A coupling: inboard CV centre >= ~150 mm');
        end
        rows = add(rows, 'Exhaust to fuel system (CV 2.2.3) and throttle cable (CV 1.5.5): 50 mm', 'FS CV 2.2.3', NaN, 50, 'info', 0, 'info', 'tank / fuel lines / cable routes are not MRSolve geometry yet: CAD check');
    end
    under = EG(:, 1) >= S.mhX(S.sisLoZ) - r & EG(:, 1) <= S.mhX(S.sisLoZ) + r;
    if any(under)
        rows = add(rows, 'MH base lateral under the engine (drop-out path)', 'packaging', min(EG(under, 3)) - (S.sisLoZ + r), NaN, 'info', 0, 'info', cite('make it bolted (FS T 3.16) or remove it if the engine must drop out', 'make it bolted (F.5.12) or remove it if the engine must drop out'));
    end
end
% --- cockpit templates FS T 4.1 / T 4.2 (T.1.1 / T.1.2, rules/cockpitTemplates.m) and the bulkhead profile FS T 3.17.7 (F.8.4.3) ---
Ct = cockpitTemplates(S, getfield_or(opts, 'cockpitObstacles', []), struct('ruleset', rs));
rows = add(rows, 'Cockpit-opening template: width margin at the USIS', cite('FS T 4.1.1', 'T.1.1'), Ct.t11margin, 0, '>=', 0, 'gate', sprintf('template plane Z %.1f, best fore-aft position', Ct.t11plane));
rows = add(rows, 'Cockpit-opening template: length room FH -> MH', cite('FS T 4.1.1', 'T.1.1'), Ct.t11length, 0, '>=', 0, 'gate', '600 mm template');
rows = add(rows, 'Internal cross-section template: vertical room (min)', cite('FS T 4.2.1', 'T.1.2'), Ct.t12margin, 0, '>=', 0, 'gate', sprintf('worst at X %.0f, sweep X %.0f..%.0f', Ct.t12worstX, Ct.t12sweep));
bw = 2 * S.bh.y + 2 * r; bh = (S.bh.z1 - S.bh.z0) + 2 * r;
rows = add(rows, sprintf('Front bulkhead outside profile %.0f x %.0f mm', bw, bh), cite('FS T 3.17.7', 'F.8.4.3'), double(bw > 400 || bh > 350), NaN, 'info', 0, 'info', ...
    ternary(bw > 400 || bh > 350, cite('over 400 x 350: standard IA needs a diagonal / X-brace (FBHS-spec tube) across the bulkhead, or an AIP test (<= 25 mm deflection)', ...
    'over 400 x 350: the bulkhead needs a diagonal / X-brace (F.3.2.1.b) across the opening, or an AIP test'), 'within 400 x 350'));
% --- SES tube sizes (FS T 3.2.1 Table 2 / F.3.4.1) ---------------------------
T = sesTubeCheck(getfield_or(opts, 'tubes', []), rs);
for k = 1:numel(T)
    rows = add(rows, sprintf('SES %s: %s', T(k).size, T(k).profile), cite('FS T 3.2.1', 'F.3.4.1'), T(k).worst, cite(0, -1e-3), '>=', 0, 'gate', ...
        [T(k).note cite(' (FS Table 2: no rounding tolerance)', ' (0.1 % rounding tolerance, F.2.4)')]);
end
% --- build tolerance (3 Nov 2026, chassis/buildTolerance.m: ISO 13920 class B, added to every gate / packaging row) ---
if getfield_or(opts, 'tolerance', true)
    BT = buildTolerance();
    for k = 1:numel(rows)
        if ~any(strcmp(rows(k).kind, {'gate', 'pack'})) || ~any(strcmp(rows(k).sense, {'>=', '<=', '<', 'in'})) || any(strcmp(rows(k).rule, {'F.3.4.1', 'FS T 3.2.1'})), continue, end
        key = [rows(k).rule ' | ' rows(k).name];
        for j = 1:size(BT.rows, 1)
            if ~isempty(regexp(key, BT.rows{j, 1}, 'once'))
                rows(k).margin = rows(k).margin + BT.rows{j, 2};
                rows(k).note = strtrim(sprintf('%s [+%.2g build tol: %s]', rows(k).note, BT.rows{j, 2}, BT.rows{j, 3}));
                break
            end
        end
    end
end
% --- g and pass --------------------------------------------------------------
g = nan(numel(rows), 1); pass = true(numel(rows), 1);
for k = 1:numel(rows)
    x = rows(k).value; L = rows(k).limit; mg = rows(k).margin;
    switch rows(k).sense
        case {'>='}, g(k) = (L + mg) - x; pass(k) = g(k) <= 1e-6;
        case {'<=', '<'}, g(k) = x - (L - mg); if strcmp(rows(k).sense, '<'), g(k) = g(k) + 1e-2; end; pass(k) = g(k) <= 1e-6;
        case 'in', g(k) = max(L(1) + mg - x, x - (L(2) - mg)); pass(k) = g(k) <= 1e-6;
        otherwise, g(k) = -inf; pass(k) = true;
    end
end
for k = 1:numel(rows), rows(k).pass = pass(k); end %#ok<AGROW>
R.rows = rows; R.g = g; R.allPass = all(pass); R.nFailed = nnz(~pass); R.ruleset = rs;
if fast, R.table = []; return, end
lim = arrayfun(@(q) mat2str(q.limit, 4), rows, 'UniformOutput', false);
R.table = table({rows.rule}', {rows.name}', [rows.value]', lim(:), {rows.sense}', pass, {rows.kind}', {rows.note}', ...
    'VariableNames', {'rule', 'check', 'value', 'limit', 'sense', 'pass', 'kind', 'note'});
R.table.margin = [rows.margin]';                     % design margin + build tolerance (pass uses it)
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end

function [c, who] = cloudClear(P, T)
% smallest surface-to-tube clearance between a point cloud P and the members of the beam model T (frameTorsionFE)
c = inf; who = '';
if isempty(P), return; end
for e = 1:size(T.E, 1)
    a = T.X(T.E(e, 1), :); b = T.X(T.E(e, 2), :); ab = b - a; L2 = ab * ab';
    t = min(max(((P - a) * ab') / L2, 0), 1); dd = sqrt(sum((P - (a + t .* ab)).^2, 2));
    [m, ~] = min(dd); rr = T.D(e) / 2;
    if m - rr < c, c = m - rr; who = T.members.member{strcmp(T.members.member, T.lab{e})}; end
end
end

function y = B_rearWheelY(S)
% rear wheel-centre half-track the half-shaft rows use (frameStations: B.rearWheelY, 605 on MR002E)
y = 605; if isfield(S, 'rearWheelY'), y = S.rearWheelY; end
end

function d = B_harnessBoxSlack()
% MR002E: under the harness bar the engine BOX top (640) gives 7.3 mm where the CAD surface gives 19.2 mm, so the fast
% box check is relaxed by the 11.9 mm difference (measured 16 Nov 2026)
d = 11.9;
end
