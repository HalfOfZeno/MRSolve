% dev_mr005f_aero (4 Nov 2026, MR005-F): the AERO TARGET from the FS 2027 scorer (designAero's method, ported to FS
% D 9.1.1 points and the FS T 8.2 box). Downforce ClA is scanned at a fixed efficiency of the ADDED downforce, L/D 3.5
% (designAero's typical FSAE multi-element package, Katz ch. 6-7; the current 4.55 / 1.85 car implies exactly 3.5 on the
% 0.55 m^2 body drag), each point scored by mr005Score (own bars, MMM-calibrated QSS, FSG26 Tmin, CoP = static front
% fraction = the speed-neutral balance, Milliken ch. 15). The scan stops at what the FS box can physically deliver:
% front wing CL3D 2.8 in ground effect x outer-front-tyre span x 0.55 m chord, rear wing CL3D 2.4 x OUTER-rear-tyre span
% (FS T 8.2.2 between 700 and 1100 mm) x 0.70 m chord, floor 0.8 x 0.9 m^2 (designAero defaults). Target = the
% points-best ClA, reported with the drop-off either side (the knee the aero group designs to).
% Writes reports/MR005F/MR005F_aero_scan.csv, aero_target.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005F'); if ~isfolder(out), mkdir(out); end
fprintf('MR005-F aero scan start %s\n', datestr(now));
car = carMR005(); g = car.geometry; tw = g.tireSectionWidth_m;
cap = 2.8 * (g.trackFront_m + tw) * 0.55 + 2.4 * (g.trackRear_m + tw) * 0.70 + 0.8 * 0.9;
LD = 3.5; CdAb = 0.55;
ClA = unique([0, 2.5, 3.5, 4.0, 4.55, 5.0, round(cap, 2)]); ClA = ClA(ClA <= cap + 1e-9);
fprintf('FS T 8.2 box can deliver ClA %.2f m^2; scanning %s at L/D %.1f\n', cap, mat2str(ClA), LD);
try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 3); end, catch ME, fprintf('no pool: %s\n', ME.message); end
P = nan(numel(ClA), 1); T = nan(numel(ClA), 4);
parfor i = 1:numel(ClA)
    c = car; c.aero.CL = ClA(i) / c.aero.A; c.aero.CD = (CdAb + ClA(i) / LD) / c.aero.A;
    if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    [P(i), T(i, :)] = mr005Score(c);
end
S = table(ClA(:), CdAb + ClA(:) / LD, P, T, 'VariableNames', {'ClA_m2', 'CdA_m2', 'fsPoints', 'times_s'}); disp(S);
[Pb, ib] = max(P); target = ClA(ib);
writetable(S, fullfile(out, 'MR005F_aero_scan.csv'));
save(fullfile(out, 'aero_target.mat'), 'S', 'target', 'LD', 'CdAb', 'cap');
fprintf('AERO TARGET: ClA %.2f m^2, CdA %.2f m^2 (L/D %.1f on body %.2f) -> %.2f FS pts; box cap %.2f\n', target, CdAb + target / LD, LD, CdAb, Pb, cap);
fprintf('AERO DONE %s\n', datestr(now));
