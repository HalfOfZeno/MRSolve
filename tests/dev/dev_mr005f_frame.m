% dev_mr005f_frame (4 Nov 2026, MR005-F): one car's frame sized on the DECIDED basis with the pickup-first mount
% ground structure (opt/optimizeFrameMembers addBraceCandidates options: engine bosses braced, braces to other load-point
% feet, <= 600 mm, 4 per load, 50 mm bracket exemption at the foot).
% Design basis (team, 4 Nov 2026): gusseted nodes IIW FAT 71, 550 km life, gammaMf 1.15 (kept: gammaMf 1.0 on top of the
% halved life spends the same margin twice, 1.15^5 ~ 2), 15 mm kerb at the cornering V95, <= 4 tube sizes, either family.
% Exchange rates: 1.208 pt/kg, 0.1087 pt per 100 N m/deg (mr005_ctx.log, QSS at the MR005 seed car).
% env MR005F_FRONT  = 'A' (design A front, reports/MR005/solve_front_car.mat) or a file name in reports/MR005F
%     MR005F_REAR   = 'MR004' (reports/MR005/solve_rear_MR004.mat, default) or a file name in reports/MR005F
%     MR005F_TAG, MR005F_FAMILY ('auto' | 'metric' | 'imperial'), MR005F_BRACE ('1' pickup-first, '0' old generator)
% Writes reports/MR005F/frame_<tag>.mat and <tag>_variables.txt.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
o5 = fullfile(root, 'reports', 'MR005'); out = fullfile(root, 'reports', 'MR005F'); if ~isfolder(out), mkdir(out); end
gv = @(n, d) ifempty(getenv(n), d);
fF = gv('MR005F_FRONT', 'A'); fR = gv('MR005F_REAR', 'MR004'); tag = gv('MR005F_TAG', 'proto');
fam = gv('MR005F_FAMILY', 'auto'); braceOn = ~strcmp(gv('MR005F_BRACE', '1'), '0');
t00 = tic; fprintf('MR005-F frame %s: front %s, rear %s, family %s, pickup-first %d, %s\n', tag, fF, fR, fam, braceOn, datestr(now));
if strcmp(fF, 'A'), F = load(fullfile(o5, 'solve_front_car.mat')); else, F = load(fullfile(out, fF)); end
if strcmp(fR, 'MR004'), Rr = load(fullfile(o5, 'solve_rear_MR004.mat')); else, Rr = load(fullfile(out, fR)); end
car = carMR005(struct('geometry', false, 'frame', false, 'layoutPath', mr005fLayout())); Ly = load(mr005fLayout());
car.geometry.hpFront = F.hp; car.geometry.hpRear = Rr.hp;
car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
car = mr005fAero(car);   % aero target: wing-mount loads and chords follow it
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
vf = fullfile(out, sprintf('%s_variables.txt', tag)); X = exportFrameVariables(car, Ly.S, Ly.B, vf);
rbFree = strcmp(gv('MR005F_RBFREE', '0'), '1');   % team 4 Nov: the rear box stays   % FS T 3.11.5: rear box optional, side-view triangulation is the test
if rbFree, fid = fopen(vf, 'a'); fprintf(fid, '\n"OPT_REAR_BOX_FREE" = 1\n'); fclose(fid); end
%% aero pickups (team: model them) - on existing nodes, pickup-first: front wing on the bulkhead lower / upper corners,
%% rear wing on the rear-box post at its top (MH-brace foot) and at the RLRAI node; tabs 30 mm off the tube centreline
%% (17.3 mm from a 25.4 mm tube surface, inside the 17.1-23 window). Wing centres inside FS 2027 T 8.2 from the pre-CFD
%% sizing (designAero: CL3D front 2.8 in ground effect, rear 2.4; spans = outer tyre faces, T 8.2.2).
Vv = struct(); Lv = splitlines(fileread(vf)); for iL = 1:numel(Lv), tk = regexp(Lv{iL}, '^"([A-Za-z0-9_]+)"\s*=\s*([-0-9.eE+]+)', 'tokens', 'once'); if ~isempty(tk), Vv.(tk{1}) = str2double(tk{2}); end, end
g = car.geometry; Rt = 1000 * g.wheelRadius_m; tw = g.tireSectionWidth_m; ClA = car.aero.CL * car.aero.A; cp = car.aero.CoP_front_frac;
cF = (cp * ClA / 2.8) / (g.trackFront_m + tw) * 1000; cR = ((1 - cp) * ClA / 2.4) / (g.trackRear_m + tw) * 1000;
av = {'AFWL', [Vv.BH_X - 35.5, Vv.BH_Y, Vv.BH_Z0 + 20]; 'AFWU', [Vv.BH_X - 35.5, Vv.BH_Y, Vv.BH_Z1 - 20]; 'ARWU', [Vv.POST_X + 35.5, Vv.POST_Y, Vv.POST_ZTOP - 20]; 'ARWL', [Vv.POST_X + 35.5, Vv.POST_Y, Vv.RLRAI_Z]};
% aero tab arm 35.5 mm (5 Nov 2026): 19.6 mm tab on a 31.75 host, 22.8 on a 25.4 - inside [17.1 23] either way (was 30: 14.1 mm)
fid = fopen(vf, 'a'); fprintf(fid, '\n');
for iA = 1:size(av, 1), p = av{iA, 2}; fprintf(fid, '"%s_X" = %.4f\n"%s_Y" = %.4f\n"%s_Z" = %.4f\n', av{iA, 1}, p(1), av{iA, 1}, p(2), av{iA, 1}, p(3)); end
fprintf(fid, '"AFW_CX" = %.4f\n"AFW_CZ" = %.4f\n"ARW_CX" = %.4f\n"ARW_CZ" = %.4f\n"AFW_CHORD" = %.1f\n"ARW_CHORD" = %.1f\n', -Rt - cF / 2, 100, Vv.RWC_X + Rt + 250 - cR / 2, 1100 - 0.15 * cR, cF, cR);
% env MR005F_ACTPOST (default 0): frameMacroModel OPT_ACT_POST - posts at the front rocker / damper X (5 Nov 2026)
if strcmp(gv('MR005F_ACTPOST', '0'), '1'), fprintf(fid, '"OPT_ACT_POST" = 1\n'); fprintf('OPT_ACT_POST on\n'); end
fclose(fid);
fprintf('aero pickups: front chord %.0f mm, rear chord %.0f mm (ClA %.2f, CoP %.2f)\n', cF, cR, ClA, cp);
FM = frameMacroModel(vf);
fprintf('load points: %s\n', strjoin(fieldnames(FM.loadNode)', ' '));
% rare case: 15 mm kerb (team basis)
basis = gv('MR005F_BASIS', 'team');   % team (FAT 71, 550 km, 15 mm kerb) | B4 (handoff like-for-like: FAT 45, 1100 km, 25 mm kerb)
if strcmp(basis, 'B4'), kerbH = 0.025; lifeKm = 1100; fatC = 45; else, kerbH = 0.015; lifeKm = 550; fatC = 71; end
K15 = kerbStrikeLoads(car, struct('height_m', kerbH));
st = getfield_or(car, 'structure', structureDefaults()); d0 = structureDefaults(); if ~isfield(st, 'loadFactors'), st.loadFactors = d0.loadFactors; end
lc = min([K15.ayMax_g, K15.curbLateralCap_g(isfinite(K15.curbLateralCap_g))]);
st.loadFactors.bumpG = K15.factor; st.loadFactors.curbVerticalG = K15.factor; st.loadFactors.curbLateralG = lc; car.structure = st;
fprintf('kerb %.0f mm: vertical factor %s, curb lateral %.2f g\n', 1000 * kerbH, mat2str(K15.factor, 3), lc);
% recurring: lap-spectrum fatigue, 550 km, FAT 71, gammaMf 1.15
FS = frameFatigueSpectrum(car, FM, struct('designLife_km', lifeKm)); FS.FAT = fatC; FS.gammaMf = 1.15;
FS.detail = sprintf('%s basis: FAT %d, m 5, gammaMf 1.15, %d km, %d mm kerb', basis, fatC, lifeKm, round(1000 * kerbH));
bo = struct();
if braceOn, bo = struct('includeEngine', true, 'toLoadNodes', true, 'maxLength', 600, 'perLoad', 4, 'footExempt', 50, 'forced', {{'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D', 'FBCP', 'FDCP', 'RBCP', 'RDCP'}}); end
o = struct('score', @(c) NaN, 'noScore', true, 'ppk', 1.208, 'ppK', 0.1087 / 100, 'structure', st, 'FS', FS, ...
    'family', fam, 'maxSkus', 4, 'braceOpts', bo, 'topologyLoaded', braceOn, 'viewCheck', @(FMx, act) frameViewTriangulation(FMx, act), 'debug', strcmp(gv('MR005F_DEBUG', '0'), '1'));
% tab-preserving OD caps (5 Nov 2026): every suspension / actuation / aero pickup host may grow only to the OD that keeps
% the tab (hole centre to tube surface) >= 17.1 mm (carMR004: MM-5 head R 11.1 + 6 mm weld toe; ISO 13920 B narrows the
% 25 mm window to [17.1 23]); env MR005F_ODCAP = 0 turns it off. Engine / diff plates are not tabs.
if ~strcmp(gv('MR005F_ODCAP', '1'), '0')
    lpn = fieldnames(FM.loadNode); lpn = lpn(~startsWith(lpn, {'ENG_', 'DIFF'})); cn = {}; cod = []; cmin = [];
    for k = 1:numel(lpn)
        p = FM.loadPoint.(lpn{k}); n = FM.loadNode.(lpn{k});
        es = find(any(FM.E == n, 2) & ~strcmp(FM.members.role(FM.elMember), 'engine')); if isempty(es), continue, end
        % the rod-end head must clear the SURFACE of every tube at the joint: member i (centreline distance d_i from the
        % hole centre) may grow to OD_i <= 2 (d_i - 17.1); the package reports the same per-surface clearance
        dd = arrayfun(@(e) segDist(p, FM.X(FM.E(e, 1), :), FM.X(FM.E(e, 2), :)), es);
        [~, qh] = min(dd);   % the tab is welded to the nearest surface: its length <= 23 sets a floor on THAT tube's OD
        for q = 1:numel(es)
            pr = FM.members.pair{FM.elMember(es(q))}; j = find(strcmp(cn, pr), 1); cap = 2 * (dd(q) - 17.1); fl = 0;
            if q == qh, fl = 2 * (dd(q) - 23); end
            if isempty(j), cn{end + 1} = pr; cod(end + 1) = cap; cmin(numel(cn)) = fl; else, cod(j) = min(cod(j), cap); cmin(j) = max(cmin(j), fl); end %#ok<AGROW>
        end
    end
    o.odMax = struct('name', {cn}, 'od', cod, 'odMin', cmin);
    fprintf('tab OD caps: %s\n', strjoin(arrayfun(@(i) sprintf('%s <= %.1f', cn{i}, cod(i)), 1:numel(cn), 'UniformOutput', false), ', '));
end
[R, carF, ~, info] = mr005Frame(car, vf, o);
fprintf('RESULT %s: %.2f kg tubes, K %.0f N m/deg, %d sizes (%s), stuck %d: %s, %.0f s\n', tag, R.mass_kg, R.Kcar_NmPerDeg, height(R.skus), ...
    strjoin(string(R.skus{:, 1})', ' '), numel(R.stuck), strjoin(R.stuck', ', '), toc(t00));
fprintf('notes:\n'); fprintf('  %s\n', R.notes{:});
save(fullfile(out, sprintf('frame_%s.mat', tag)), 'R', 'carF', 'info', 'K15', 'FS', 'bo', 'fF', 'fR', 'vf', 'X');
fprintf('FRAME DONE %s\n', datestr(now));

function v = ifempty(v, d)
if isempty(v), v = d; end
end
function d = segDist(p, a, b)
% distance from point p to segment a-b (mm)
u = b - a; t = max(0, min(1, ((p - a) * u') / max(u * u', eps))); d = norm(p - (a + t * u));
end
