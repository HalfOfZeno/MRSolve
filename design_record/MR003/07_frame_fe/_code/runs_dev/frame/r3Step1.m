function out = r3Step1(I, variants)
%R3STEP1 r3 start set, brace-foot variants (17 Nov 2026, frame workstream): K, mass, T 1.1.11 views, pickup-node test,
% clearances. I = r3Inputs(); variants = cell of opts structs (default PT and CT on the 1.25 family, bay A).
if nargin < 2 || isempty(variants)
    variants = {struct('brace', 'PT'), struct('brace', 'CT')};
end
out = cell(numel(variants), 1);
for k = 1:numel(variants)
    o = variants{k};
    M = bfeModelR3(I.S, I.hpF, I.hpR, o);
    R = bfeR3Solve(M, I.S, struct('cloud', I.cloud, 'ie', I.ie, 'rearKO', I.rearKO));
    R.opts = o; R.M = M; R = rmfield(R, 'F'); out{k} = R;
    v = R.views; pt = R.pickupTest;
    fprintf('%-38s K %7.1f N m/deg | tubes %5.2f + plates %4.2f = %5.2f kg | %d members, %d zero modes, %d warn\n', ...
        M.topology, R.K, R.massTube, R.massPlate, R.mass, R.nMembers, R.zeroModes, numel(R.warn));
    fprintf('   views FBHS %d SIS %d MHBS %d | brace side %.2f / 3-D %.2f deg, L %.0f', v.FBHS, v.SIS, v.MHBS, ...
        M.info.braceAngleSide, M.info.braceAngle3D, M.info.braceLength);
    if isfield(M.info, 'CT'), fprintf(' | CT Z %.1f (side %.1f, 3-D %.1f)', M.info.CT.z, M.info.CT.zSideView, M.info.CT.z3D); end
    fprintf('\n   pickup test fails: %s\n', strjoin(strcat(pt.pickup(~pt.pass), '(', pt.node(~pt.pass), sprintfc(' %.0f deg)', pt.planAngleMax(~pt.pass))), ', '));
    if isfield(R, 'clear')
        c = R.clear; bad = c(c.engineMargin_mm < 0, :);
        fprintf('   engine: min margin %.1f mm; < 0: %s\n', R.engineMinMargin, strjoin(strcat(bad.member, sprintfc(' %.1f', bad.engineMargin_mm)), ', '));
        c2 = sortrows(c, 'ieMargin_mm'); bad2 = c2(c2.ieMargin_mm < 0, :);
        fprintf('   IE: min margin %.1f mm; < 0: %s\n', R.ieMinMargin, strjoin(strcat(bad2.member, ' / ', bad2.ieCapsule, sprintfc(' %.1f', bad2.ieMargin_mm)), ', '));
        if isfield(R, 'filterMargin'), fprintf('   filter %s: min margin %.1f to %s\n', R.filterName, R.filterMargin, R.filterMember); end
        c3 = sortrows(c, 'rearMargin_mm'); bad3 = c3(c3.rearMargin_mm < 0, :);
        fprintf('   rear (diff / sprocket / chain / half shafts): min margin %.1f; < 0: %s\n', R.rearMinMargin, strjoin(strcat(bad3.member, ' / ', bad3.rearObject, sprintfc(' %.1f', bad3.rearMargin_mm)), ', '));
    end
    if ~isempty(R.warn), fprintf('   warn: %s\n', strjoin(R.warn(1:min(4, end)), ' | ')); end
end
end
