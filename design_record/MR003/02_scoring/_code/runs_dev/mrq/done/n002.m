% n002: greps + info (read-only)
pats = {'wheelRateF_Npmm', 'heave_travel(', 'carCompliance(', 'transientBuildModel(', 'roll_gradient_deg_per_g', 'LMUY', 'muScale', 'gripScale', 'ayScale', 'tyreRate_Npmm', 'antiDiveFront'};
dd = dir(fullfile(R0, '**', '*.m')); dd = dd(~contains({dd.folder}, {'archive', '.git', [filesep 'runs' filesep], [filesep 'tests' filesep], [filesep 'reports' filesep]}));
for p = 1:numel(pats)
    fprintf('--- %s\n', pats{p});
    for k = 1:numel(dd)
        tx = fileread(fullfile(dd(k).folder, dd(k).name)); ln = splitlines(string(tx)); hit = find(contains(ln, pats{p}));
        for h = hit(:)', s2 = strtrim(ln(h)); if startsWith(s2, '%'), continue, end, if strlength(s2) > 200, s2 = extractBefore(s2, 200); end, fprintf('%s:%d: %s\n', strrep(fullfile(dd(k).folder, dd(k).name), R0, ''), h, s2); end
    end
end
fprintf('ctx.Vc %s  barSearch:\n', mat2str(ctx.Vc, 4)); disp(ctx.barSearch); disp(ctx.Pmax); disp(ctx.stretch); disp(ctx.efficiency);
fprintf('n AX tracks %d, END %d\n', numel(ctx.tracks.autocross), numel(ctx.tracks.endurance));
tf = fieldnames(carB.tires); fprintf('%s ', tf{:}); fprintf('\n');
disp(carB.structure.compliance); disp(carB.setup.damper); disp(carB.powertrain.driveline.lsd); disp(carB.sim);
try, disp(carB.powertrain.control), catch e, disp(e.message), end
d = carDerive(carB); dd2 = d.derived; fprintf('LLTD_front %.4f rollGrad %.4f  wheelRate F %.2f R %.2f  rideFreq %s\n', dd2.LLTD_front, getfield_or(dd2, 'rollGradient_degPerG', NaN), getfield_or(dd2, 'wheelRateFront_Npmm', NaN), getfield_or(dd2, 'wheelRateRear_Npmm', NaN), mat2str(getfield_or(dd2, 'rideFreq_Hz', NaN)));
fn = fieldnames(dd2); fprintf('%s ', fn{:}); fprintf('\n');
disp(veh.kin);
mp = carB.aero.maps.full; disp(mp); disp(mp.hF_mm(:)'); disp(mp.hR_mm(:)'); disp(mp.ClA); disp(mp.CoP);
