function M = r6Final(M)
%R6FINAL Compliance and packaging members on top of an r6Model2 model (18 Nov 2026, SHADOW frame2):
%  1. Surface envelope (FS T 1.1.18 / CV 1.3.1): the plane from the main-hoop top runs to the REARMOST T 3.2 STRUCTURE. The
%     intake (plenum, throttle, filter) is inside it only if the rear post is T 3.2 tubing, so CU-PM, CL-PB, PB-PM, PM-PT and
%     get a class floor of C (25.4 x 1.245: wall >= 1.2, I 6909 >= 6695 mm^4, T 3.2.5). PT-CU is NOT in the list: the plane ends on PT,
%     which the post PM-PT carries; the diagonal PT-CU only braces it and stays a free (N) member.
%  2. Rack host: the NARRco rack axis (TRI) is 84 mm from PU. A lateral between the two D19 rails PU-F8 at the rack X gives it
%     its own clamp host (node RK on each rail, tube N), ahead of the T 4.2.1 template sweep.
T = M.members; lo = {'CU','PM'; 'CL','PB'; 'PB','PM'; 'PM','PT'};
for k = 1:size(lo, 1)
    r = find((strcmp(T.a, lo{k, 1}) & strcmp(T.b, lo{k, 2})) | (strcmp(T.a, lo{k, 2}) & strcmp(T.b, lo{k, 1})), 1);
    if ~isempty(r) && strcmp(T.tube{r}, 'N'), T.tube{r} = 'C'; T.note{r} = [T.note{r} ' [C floor: surface envelope T 1.1.18]']; end
end
M.members = T; n = M.allNodes; xr = M.rackX; t = (xr - n.PU(1)) / (n.F8(1) - n.PU(1)); rk = n.PU + t * (n.F8 - n.PU);
M = bfeSplit(M, 'PU', 'F8', 'RK', rk);
M.members = [M.members; cell2table({'RK', 'RK_', 'n', 'mount', 'N', 'steering rack host lateral (rack clamps)'}, 'VariableNames', M.members.Properties.VariableNames)];
end
