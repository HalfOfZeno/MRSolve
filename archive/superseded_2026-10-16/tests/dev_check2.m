cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup;
fid = fopen('tests/results/review_check2.txt', 'w'); c = onCleanup(@() fclose(fid));
try
car = carDerive(carDefault()); veh = build_vehicle(car); ggv = build_ggv(veh, 0:0.5:45); M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
o2 = struct('veh', veh, 'M', M, 'ggv', ggv); tr = tracks_fsae(1, veh);
t1 = tic; S = stabilitySuite(car, struct('veh', veh, 'M', M, 'ggv', ggv, 'quick', false)); fprintf(fid, 'SUITE %.1f s\n', toc(t1));
T = S.summary; for i = 1:height(T), fprintf(fid, '%-58s %9.2f %-8s %s\n', T.Metric{i}, T.Value(i), T.Unit{i}, T.Verdict{i}); end
for k = 1:numel(S.findings), fprintf(fid, '* %s\n', S.findings{k}); end
catch ME
fprintf(fid, 'ERROR: %s\n', ME.message); for k = 1:numel(ME.stack), fprintf(fid, '  %s line %d\n', ME.stack(k).name, ME.stack(k).line); end
end
fprintf(fid, 'DONE %s\n', char(datetime('now')));
