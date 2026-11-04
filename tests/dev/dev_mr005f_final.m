% dev_mr005f_final (4 Nov 2026, MR005-F): pick the front, slide its front legs along their hinge axes onto one post, size
% the frame on the team basis, write the R2 CAD package.
% PICK (lexicographic, handoff 5.2): feasible -> fewest kinematic bands missed (opt/kinematicTargets) -> FS 2027 points on
% the QSS (mr005Score: FSG26 Tmin, full aero, MR004 rear, design A frame mass so only the corner differs). Fronts within
% 2 sigma (3 pts; sigma ~1.5 from the bar search, handoff) go to the 7-DOF (accel / skid / autocross, endurance by the
% autocross ratio) on the same bars and the best 7-DOF wins.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); o5 = fullfile(root, 'reports', 'MR005'); out = fullfile(root, 'reports', 'MR005F');
fprintf('MR005-F final start %s\n', datestr(now));
Fs = dir(fullfile(out, 'solve_front_*.mat')); Fs = Fs(~contains({Fs.name}, 'final'));
Rr = load(fullfile(o5, 'solve_rear_MR004.mat'));
K = kinematicTargets('front'); bands = {'rcHeight', K.rcHeight_mm; 'trail', K.trail_mm; 'ackermann', K.ackermannPct_fullLock; 'kpi', K.kpi_deg; ...
    'scrub', K.scrub_mm; 'caster', K.caster_deg; 'anti', K.anti_pct};
n = numel(Fs); feas = false(n, 1); miss = zeros(n, 1); P = nan(n, 1); hp = cell(n, 1); missNames = cell(n, 1);
for i = 1:n
    S = load(fullfile(out, Fs(i).name)); hp{i} = S.hp; feas(i) = S.RR.feasible; d = S.d1; mn = {};
    for b = 1:size(bands, 1)
        v = d.(bands{b, 1}); lo = bands{b, 2}(1); hi = bands{b, 2}(2); tol = 0.02 * (hi - lo);
        if v < lo - tol || v > hi + tol, miss(i) = miss(i) + 1; mn{end + 1} = sprintf('%s %.1f', bands{b, 1}, v); end %#ok<AGROW>
    end
    missNames{i} = strjoin(mn, ', ');
    fprintf('%-26s feasible %d, bands missed %d (%s), bump steer %.3f, roll camber %.3f\n', Fs(i).name, feas(i), miss(i), missNames{i}, d.bumpSteer, d.rollCamber);
end
mkCar = @(h) mr005fSetFront(carMR005(), h, Rr.hp);
parfor i = 1:n
    P(i) = mr005Score(mkCar(hp{i}));
end
for i = 1:n, fprintf('%-26s QSS %.2f FS pts\n', Fs(i).name, P(i)); end
key = [~feas, miss, -P]; [~, o] = sortrows(key); best = o(1);
tie = o(feas(o) == feas(best) & miss(o) == miss(best) & P(o) >= P(best) - 3);
P7 = nan(n, 1);
if numel(tie) > 1
    L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
    hpT = hp(tie); p7 = nan(numel(tie), 1);
    parfor q = 1:numel(tie)
        p7(q) = mr005fSevenDof(mkCar(hpT{q}), ctx, Vc, Tmin);
    end
    P7(tie) = p7; [~, ib] = max(p7); best = tie(ib);
    for q = 1:numel(tie), fprintf('7-DOF tie-break %-26s %.2f pts\n', Fs(tie(q)).name, p7(q)); end
end
fprintf('FRONT PICK: %s (QSS %.2f, 7-DOF %.2f)\n', Fs(best).name, P(best), P7(best));
writetable(table({Fs.name}', feas, miss, missNames, P, P7, 'VariableNames', {'front', 'feasible', 'bandsMissed', 'missed', 'qssPoints', 'sevenDofPoints'}), ...
    fullfile(out, 'MR005F_front_pick.csv'));
% slide the front legs along their hinge axes onto one post (kinematics exactly unchanged)
car = mr005fSetFront(carMR005(struct('geometry', false, 'frame', false)), hp{best}, Rr.hp); Ly = load(fullfile(o5, 'MR005_layout.mat'));
vt = fullfile(tempdir, 'mr005f_pre_slide.txt'); exportFrameVariables(car, Ly.S, Ly.B, vt);
[hpS, sl] = slideFrontLegs(hp{best}, vt);
if sl.feasible
    fprintf('slide: front legs to X %.1f (%d posts), tabs %s mm, slide %s mm\n', sl.Xc, sl.posts, mat2str(sl.tab, 3), mat2str(sl.slide, 3));
else
    hpS = hp{best}; fprintf('slide: no feasible common post inside the tab window - pivots kept where the solve put them\n');
end
SB = load(fullfile(out, Fs(best).name)); RR = SB.RR; d1 = SB.d1; hp = hpS; slideInfo = sl; pickedFrom = Fs(best).name; %#ok<NASGU>
save(fullfile(out, 'solve_front_final.mat'), 'hp', 'RR', 'd1', 'slideInfo', 'pickedFrom');
%% side studies on the picked front, in their own processes (not on the CAD path): adjustability (per-event setups ->
%% shims / threads / bar range) and the equal-mass torsion test at K 1290 and 4800 N m/deg
for jb = {'job_mr005f_adjust.bat', 'job_mr005f_k1290.bat', 'job_mr005f_k4800.bat'}, system(sprintf('start "" /min cmd /c tests\\dev\\%s', jb{1})); end

setenv('MR005F_FRONT', 'solve_front_final.mat'); setenv('MR005F_TAG', 'final'); setenv('MR005F_FAMILY', 'auto'); setenv('MR005F_DEBUG', '0');
run(fullfile(root, 'tests', 'dev', 'dev_mr005f_frame.m'));
setenv('MR005F_TAG', 'final'); setenv('MR005F_REL', 'R2');
run(fullfile(root, 'tests', 'dev', 'dev_mr005f_package.m'));
%% like-for-like benchmark (handoff basis B4: FAT 45, 1100 km, 25 mm kerb, own frame, mr005Score): the final car re-sized on the
%% basis MR004 (337.43) and design A (336.12) were scored on, so "outperforms or ties" compares like with like
setenv('MR005F_FRONT', 'solve_front_final.mat'); setenv('MR005F_TAG', 'final_B4'); setenv('MR005F_FAMILY', 'auto'); setenv('MR005F_BASIS', 'B4');
run(fullfile(root, 'tests', 'dev', 'dev_mr005f_frame.m')); setenv('MR005F_BASIS', 'team');
DB = load(fullfile(out, 'frame_final_B4.mat')); pB4 = mr005Score(DB.carF);
PK = load(fullfile(out, 'R2', 'package.mat'));
BM = table({'MR004 (handoff B4)'; 'MR005 design A (handoff B4)'; 'MR005-F, B4 basis (like-for-like)'; 'MR005-F, team basis (CAD)'}, ...
    [337.43; 336.12; pB4; PK.pF], [NaN; 40.81; DB.R.mass_kg; PK.R.mass_kg], [1288; 1290; DB.R.Kcar_NmPerDeg; PK.R.Kcar_NmPerDeg], ...
    'VariableNames', {'car', 'fsPointsQSS', 'tube_kg', 'K_NmPerDeg'});
disp(BM); writetable(BM, fullfile(out, 'R2', 'MR005F_benchmark.csv'));
fprintf('FINAL DONE 

