function y = circular_movmean(x, w)
%CIRCULAR_MOVMEAN Moving average of x with circular (wrap-around) boundary
% handling, window length 2*w+1. Shared utility used by
% generate_procedural_track.m and import_gps_track.m to smooth
% curvature traces derived by finite-differencing a closed point sequence
% (numeric differentiation amplifies high-frequency noise; a short
% circular moving average removes it without disturbing the closed-loop
% periodicity).
%
%   y = circular_movmean(x, w)
%   x : row vector, values around a CLOSED loop (x(end) is adjacent to x(1))
%   w : half-window (window length = 2*w+1); w=0 returns x unchanged

if w < 1
    y = x;
    return;
end
n = numel(x);
% Guard: a window half-width >= n would make x(end-w+1:end) / x(1:w)
% index past or wrap over the whole vector (invalid or duplicated
% indices) for pathologically short point sequences. Clamp to the
% largest half-window that still leaves a well-defined circular window.
w = min(w, floor(n/2));
if w < 1
    y = x;
    return;
end
xp = [x(end-w+1:end), x, x(1:w)];
y  = conv(xp, ones(1, 2*w+1) / (2*w+1), 'valid');   % vectorised moving mean
end
