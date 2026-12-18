function M = msBuild(I5, sel, mounts0, legs, fo)
%MSBUILD Mass study: the r6 model before sizing, built the way r6_baseline_for_mass_study.mat was built:
% r6Model2(sel) -> rackX -> r6Final (here msFinal, switchable) -> pinned carrier legs LNK 12 x 6.
if nargin < 5, fo = struct(); end
M = r6Model2(I5, sel, mounts0); M.rackX = I5.hpF.tie.inner0(1); M = msFinal(M, fo);
M.tubes.LNK = [12 6];
for k = 1:numel(legs)
    a = legs{k}{1}; b = legs{k}{2};
    q = (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
    if nnz(q) ~= 1, error('msBuild:leg', 'leg %s-%s: %d rows', a, b, nnz(q)); end
    M.members.tube(q) = {'LNK'};
end
end
