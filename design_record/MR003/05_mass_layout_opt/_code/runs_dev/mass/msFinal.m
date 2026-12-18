function M = msFinal(M, fo)
%MSFINAL Mass-study copy of frame2/r6Final (18 Nov 2026) with its two additions switchable, for the 'if waived' lines:
%   fo.cfloor (true)  rear side-frame members CU-PM, CL-PB, PB-PM, PM-PT floored at tube C (surface envelope, T 1.1.18 / CV 1.3.1)
%   fo.rack   (true)  steering-rack host lateral RK-RK_ (tube N) on a split of the D19 rail PU-F8 at the rack X
% With fo empty this is r6Final.
if nargin < 2 || isempty(fo), fo = struct(); end
if gf(fo, 'cfloor', true)
    T = M.members; lo = {'CU','PM'; 'CL','PB'; 'PB','PM'; 'PM','PT'};
    for k = 1:size(lo, 1)
        r = find((strcmp(T.a, lo{k, 1}) & strcmp(T.b, lo{k, 2})) | (strcmp(T.a, lo{k, 2}) & strcmp(T.b, lo{k, 1})), 1);
        if ~isempty(r) && strcmp(T.tube{r}, 'N'), T.tube{r} = 'C'; T.note{r} = [T.note{r} ' [C floor: surface envelope T 1.1.18]']; end
    end
    M.members = T;
end
if gf(fo, 'rack', true)
    n = M.allNodes; xr = M.rackX; t = (xr - n.PU(1)) / (n.F8(1) - n.PU(1)); rk = n.PU + t * (n.F8 - n.PU);
    M = bfeSplit(M, 'PU', 'F8', 'RK', rk);
    M.members = [M.members; cell2table({'RK', 'RK_', 'n', 'mount', 'N', 'steering rack host lateral (rack clamps)'}, 'VariableNames', M.members.Properties.VariableNames)];
end
end
function v = gf(s, f, d), if isfield(s, f), v = s.(f); else, v = d; end, end
