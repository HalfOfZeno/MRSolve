% b005: scorer sensitivities of the base car RB_r6p3b (for the body / cooling / floor trade): one change per run.
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin'); addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\aero2', '-begin');
fid = fopen(fullfile(BD, 'work', 'b005_progress.txt'), 'w');
cs = {}; nm = {};
c = a2Scale(car0, 1, 1.03, 0); cs{end+1} = c; nm{end+1} = 'CdA x1.03';
c = a2Scale(car0, 1.03, 1, 0); cs{end+1} = c; nm{end+1} = 'ClA x1.03';
c = a2Scale(car0, 1, 1, 0.02); cs{end+1} = c; nm{end+1} = 'CoP +0.02';
c = car0; mc = c.mass.components; k = find(strncmp({mc.name}, 'Radiator', 8)); mc(k).mass_kg = mc(k).mass_kg + 5; c.mass.components = mc; cs{end+1} = c; nm{end+1} = 'mass +5 kg (radiator row)';
R5 = struct('name', nm, 'S', []);
for q = 1:numel(cs)
    t0 = tic; S = fsScoreCar(cs{q}, ctx, 'qss'); R5(q).S = S;
    s = sprintf('%-26s capped %.3f uncapped %.4f stretch %.4f | dU %+.3f dS %+.3f | times %s bars %s (%.0f s)', nm{q}, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, ...
        S.pointsUncapped.total - S0.pointsUncapped.total, S.stretch.pointsCapped.total - S0.stretch.pointsCapped.total, mat2str(round(S.times(:)', 3)), mat2str(round(S.bars)), toc(t0));
    fprintf('%s\n', s); fprintf(fid, '%s\n', s);
end
fclose(fid); save(fullfile(BD, 'work', 'b005_sens.mat'), 'R5');
