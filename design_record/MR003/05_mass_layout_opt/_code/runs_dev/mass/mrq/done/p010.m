% p010: scan of the front stub landing direction / offset / boss spacer against the engine cloud and the bolt-insertion corridor
C3 = ko5.cloud; dseg = @(P, a, b) vecnorm(P - (a + min(max(((P - a) * (b - a)') / ((b - a) * (b - a)'), 0), 1) .* (b - a)), 2, 2); tT = 10; a36 = (0:10:350)';
for k = 1:2, f = ED.ft(k); P2 = f.P([1 3]); o = f.sg * (C3(:, 2) - f.P(2)); dx = C3(:, [1 3]) - P2; rr = hypot(dx(:, 1), dx(:, 2)); near = rr < 110 & o > -15; Pn = C3(near, :); on = o(near); rn = rr(near);
    ut = (f.ME([1 3]) - P2) / norm(f.ME([1 3]) - P2); res = zeros(0, 9);
    for sp = [0 3 6 9 12], for rs = [32 36 40 44], for ang = -180:10:170
        Ls2 = P2 + rs * [cosd(ang) sind(ang)]; Lt2 = P2 + 27 * ut; if norm(Ls2 - Lt2) < 15.875 + 12.7 + 6, continue, end
        pts = [P2 + 20 * [cosd(a36) sind(a36)]; Ls2 + 18 * [cosd(a36) sind(a36)]; Lt2 + 15.5 * [cosd(a36) sind(a36)]]; h = convhull(pts(:, 1), pts(:, 2)); pgT = polyshape(pts(h(1:end - 1), 1), pts(h(1:end - 1), 2));
        in = isinterior(pgT, Pn(:, 1), Pn(:, 3)) & rn > f.Rb + 3.5; if any(in), cTab = sp - max(on(in)); else, cTab = 99; end        % gap between the tab inner face and the engine under the tab
        yo = f.P(2) + f.sg * (sp + tT); LsP = [Ls2(1) yo Ls2(2)]; LtP = [Lt2(1) yo Lt2(2)]; mo = on > sp + tT + 0.5;
        cS = min(dseg(Pn(mo, :), LsP, f.M8)) - 15.875; cT = min(dseg(Pn(mo, :), LtP, f.ME)) - 12.7;
        q = linspace(0, 1, 60)'; ax = [f.P(1) yo f.P(3)] + q * [0 f.sg * 45 0]; cor = min(min(pdist2(ax, LsP + q * (f.M8 - LsP)))) - 15.875;   % free radius left around the bolt axis by the stub
        res(end + 1, :) = [sp rs ang cTab cS cT cor min([cTab cS cT]) norm(f.M8 - LsP)]; %#ok<AGROW>
    end, end, end
    ok = res(:, 8) >= 2 & res(:, 7) >= 9; R1 = sortrows(res(ok, :), [1 2 -7]); fprintf('%s: feasible (engine gaps >= 2 mm, corridor radius >= 9 mm): sp rs ang | tabGap stubClr strutClr corridorR minClr stubLen\n', f.name);
    for sp = [0 3 6 9 12], Rq = R1(R1(:, 1) == sp, :); fprintf('  spacer %d: %d feasible\n', sp, size(Rq, 1)); fprintf('   %2d %2d %4d | %5.1f %5.1f %5.1f %5.1f %5.1f %5.0f\n', Rq(1:min(5, end), :)'); end
    na = round(atan2d(f.M8(3) - f.P(3), f.M8(1) - f.P(1)) / 10) * 10; Rq = res(res(:, 3) == na, :); fprintf('  natural direction %d deg:\n', na); fprintf('   %2d %2d %4d | %5.1f %5.1f %5.1f %5.1f %5.1f %5.0f\n', Rq');
end
