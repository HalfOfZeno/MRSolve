% dev_mr004_floorlat_test (4 Nov 2026): does a front-bay floor lateral at the post feet (under a pedal box raised onto it)
% cure the lower-FBHS bending? The provisional MR004 frame: lower FBHS stuck at ratio 1.9 in max braking - the front-leg
% pickups' lateral (Y) load has no lateral at the posts (the pedal box fills the floor), so the side plane bends.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004');
car4 = carMR004(struct('frame', false));
vf = fullfile(out, 'floorlat_variables.txt'); copyfile(fullfile(out, 'MR004_variables.txt'), vf);
txt = fileread(vf); if ~contains(txt, 'OPT_POST_TO_UPPER'), fid = fopen(vf, 'a'); fprintf(fid, '"OPT_POST_TO_UPPER" = 1\n'); fclose(fid); end
FM = frameMacroModel(vf);
M = FM.members; E = FM.E; em = FM.elMember; X = FM.X;
add = 0;
for pn = {'FLFAI post', 'FUFAI post', 'rack post'}
    mL = find(strcmp(M.name, [pn{1} '_L'])); mR = find(strcmp(M.name, [pn{1} '_R'])); rl = find(strcmp(M.name, 'FBHS lower_L')); rr = find(strcmp(M.name, 'FBHS lower_R'));
    if isempty(mL) || isempty(mR), continue, end
    nL = intersect(unique(E(em == mL, :)), unique(E(em == rl, :))); nR = intersect(unique(E(em == mR, :)), unique(E(em == rr, :)));
    if isempty(nL) || isempty(nR), continue, end
    E(end + 1, :) = [nL(1) nR(1)]; nm = ['floor lateral at ' pn{1}];
    M = [M; {nm, 'mount', 'front-bay floor lateral (pedal tray on top)', 'NS', nm, 'C', norm(X(nL(1), :) - X(nR(1), :)), false, false}]; %#ok<AGROW>
    em(end + 1, 1) = height(M); add = add + 1;
    fprintf('added %s: Z %.0f, width %.0f mm (pedal box base would sit at Z >= %.0f)\n', nm, X(nL(1), 3), norm(X(nL(1), :) - X(nR(1), :)), X(nL(1), 3) + 12.7 + 3);
end
FM.E = E; FM.elMember = em; FM.members = M;
R = optimizeFrameMembers(FM, car4, struct('family', 'imperial', 'debug', true));
fprintf('WITH FLOOR LATERALS (%d): frame %.2f kg tubes (MR003 sizes %.2f), car K %.0f, stuck: %s\n', add, R.mass_kg, R.baseline.mass_kg, R.Kcar_NmPerDeg, strjoin(R.stuck', ', '));
T = R.members(contains(R.members.member, {'FBHS lower', 'floor lateral at', 'post'}), {'member', 'sku', 'mass_kg', 'stressRatio', 'governingCase'}); disp(T);
save(fullfile(out, 'floorlat_test.mat'), 'R');
fprintf('FLOORLAT DONE %s\n', datestr(now));
