cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; clear mex; setup;
logf = 'tests/results/compile28.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
    car = carDerive(carDefault()); veh = build_vehicle(car); M = transientBuildModel(car, veh);
    lg(sprintf('nStates %d', M.nStates));
    t0 = tic; transientCompile(car); lg(sprintf('compile done in %.0f s', toc(t0)));
    M.useMex = transientMexOk(M); lg(sprintf('mexOk %d', M.useMex));
    x = zeros(M.nStates, 1); x(4) = 14; x(13:16) = 14 / M.R; x(25:28) = 75; ctrl = [deg2rad(3) 0.3 0 3 0 0 0];
    [xd1, o1] = transientDerivs(x, ctrl, M);
    [xn, o2] = transientStep_mex(x, ctrl, M, 0);
    lg(sprintf('mex vs m: max|dFySS| %.3g, max|dFz| %.3g, gripT %s', max(abs(o2.FySS - o1.FySS)), max(abs(o2.Fz - o1.Fz)), mat2str(o2.gripT)));
    [xn2, ~] = transientStep_mex(x, ctrl, M, 0.002); lg(sprintf('step ok, dT %s', mat2str(xn2(25:28).' - 75, 3)));
catch ME
    lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
