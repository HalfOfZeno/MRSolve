% dev_mr002_tab_sens (2 Nov 2026): sensitivity of the MR002 corner metrics to moving the
% chassis pickups outboard (tab allowance) WITHOUT re-optimising. Read-only: writes nothing.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
car = carMR002(); car = carDerive(car, 'standard', true);
G = load(fullfile(root, 'reports', 'MR002', 'MR002_geometry.mat'));
rpF = rankedParams(car, 'front'); rpR = rankedParams(car, 'rear');
cF0 = hpToCorner(G.hpFront, rpF, 'front'); cR0 = hpToCorner(G.hpRear, rpR, 'rear');
fprintf('FRONT pickups: UMF %s UMR %s LMF %s LMR %s\n', mat2str(cF0.upper.mf, 5), mat2str(cF0.upper.mr, 5), mat2str(cF0.lower.mf, 5), mat2str(cF0.lower.mr, 5));
fprintf('REAR  pickups: UMF %s UMR %s LMF %s LMR %s\n', mat2str(cR0.upper.mf, 5), mat2str(cR0.upper.mr, 5), mat2str(cR0.lower.mf, 5), mat2str(cR0.lower.mr, 5));
[dF0, gF0] = evaluateCornerR(cF0, rpF); [dR0, gR0] = evaluateCornerR(cR0, rpR);
fprintf('baseline front gMax %.3f, rear gMax %.3f\n', max(gF0), max(gR0));
fn = {'rcHeight','rcMigration','rollCamber','camberGain','bumpSteer','heaveCamber','caster','kpi','scrub','trail','anti','kingpinLength'};
fprintf('\nFRONT: shift both FH-leg pickups (upper.mr, lower.mr) outboard by dy [mm]; delta vs baseline\n%6s', 'dy'); fprintf('%12s', fn{:}); fprintf('%8s\n', 'gMax');
for dy = [0 2 3.5 5 8 12]
    c = cF0; c.upper.mr(2) = c.upper.mr(2) + dy; c.lower.mr(2) = c.lower.mr(2) + dy;
    [d, g] = evaluateCornerR(c, rpF);
    fprintf('%6.1f', dy); for k = 1:numel(fn), fprintf('%12.4f', d.(fn{k}) - dF0.(fn{k})); end; fprintf('%8.3f\n', max(g));
end
fprintf('\nREAR: MH-leg pickups (upper.mf, lower.mf) outboard to Y=%s ; post pickups (upper.mr, lower.mr) to Y=%s (no re-optimisation)\n%12s', '[a]', '[b]', 'case');
fprintf('%12s', fn{:}); fprintf('%8s\n', 'gMax');
cases = {'MH+5.7',  5.7, 0, 0; 'post->275.7', 0, 1, 1; 'both', 5.7, 1, 1};
for i = 1:size(cases, 1)
    c = cR0; dmh = cases{i, 2};
    c.upper.mf(2) = c.upper.mf(2) + dmh; c.lower.mf(2) = c.lower.mf(2) + dmh;
    if cases{i, 3}, c.upper.mr(2) = min(max(c.upper.mr(2), 275.7), 292.7); c.lower.mr(2) = min(max(c.lower.mr(2), 275.7), 292.7); end
    [d, g] = evaluateCornerR(c, rpR);
    fprintf('%12s', cases{i, 1}); for k = 1:numel(fn), fprintf('%12.4f', d.(fn{k}) - dR0.(fn{k})); end; fprintf('%8.3f\n', max(g));
end
