function ok = transientMexOk(M)
%TRANSIENTMEXOK True if a compiled transientStep_mex exists and accepts this
% model struct (sizes match the build). Falls back silently otherwise.
ok = false;
if exist('transientStep_mex', 'file') ~= 3, return, end
try
    x = zeros(M.nStates, 1); x(4) = 5; x(13:16) = 5 / M.R;
    xd1 = transientStep_mex(x, [0 0.2 0 2 0 0 0], M, 0.002);
    xd2 = transientStep(x, [0 0.2 0 2 0 0 0], M, 0.002);
    ok = all(isfinite(xd1)) && max(abs(xd1 - xd2)) < 1e-6 * (1 + max(abs(xd2)));
catch
    ok = false;
end
end
