function [idx, sC, eLat, hdg] = pathProgress(X, Y, idx, xT, yT, hT, sT, Ltr, closed)
%PATHPROGRESS Nearest path node in a forward window from the last one, plus
% the signed lateral offset (left positive), the local heading and the arc
% position. Shared by transientLapSim and the manoeuvre simulations.
N = numel(xT);
win = 0:60;
if closed, cand = mod(idx - 1 + win, N) + 1; else, cand = min(idx + win, N); end
d2 = (xT(cand) - X).^2 + (yT(cand) - Y).^2;
[~, k] = min(d2); idx = cand(k);
hdg = hT(idx);
dxp = X - xT(idx); dyp = Y - yT(idx);
along = dxp * cos(hdg) + dyp * sin(hdg);
eLat = -dxp * sin(hdg) + dyp * cos(hdg);
sC = sT(idx) + along;
if closed && idx == 1 && along < 0, sC = Ltr + along; end     % just before the line
end
