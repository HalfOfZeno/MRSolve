% IE vs rear actuation sweep (18 Nov 2026): exhaust / intake capsules against the R05A pushrod, rocker and damper over the travel.
% Conservative sweep: rocker angle -20..+20 deg about its axis (solved sweep 33.4 deg over +-25/30 mm), pushrod outer end +-30 mm in Z,
% every combination (the true motion couples them, so this over-covers). Part radii: pushrod 8, rocker 20, damper 25 (cornerEnvelopes).
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F2 = fullfile(R0, 'runs', '_dev', 'frame2'); load(fullfile(F2, 'r6_inputs.mat')); G_ = load(fullfile(F2, 'ie_revG_plenum.mat'));
h = I5.hpR; piv = h.bellcrank.pivot(:)'; u = h.bellcrank.axisDir(:)' / norm(h.bellcrank.axisDir); rp0 = h.bellcrank.pushrodArmPoint0(:)'; rd0 = h.bellcrank.damperArmPoint0(:)'; dc = h.damper.chassisPoint(:)'; po0 = h.pushrod.inboardOnArm(:)';
rot = @(p, th) piv + (p - piv) * cosd(th) + cross(u, p - piv) * sind(th) + u * dot(u, p - piv) * (1 - cosd(th));
seg = @(a, b, n) a + linspace(0, 1, n)' .* (b - a);
ie = ko5.ie; ie(19).P = G_.PG; use = [1:7 11:22];
best = inf(numel(ie), 3); lab = {'pushrod', 'rocker', 'damper'}; rad = [8 20 25];
for side = [1 -1]
    m = [1 side 1];
    for th = -20:4:20
        rp = rot(rp0, th); rd = rot(rd0, th);
        for dz = -30:10:30
            po = po0 + [0 0 dz];
            parts = {seg(po, rp, 25) .* m, [seg(piv, rp, 8); seg(piv, rd, 8); seg(rp, rd, 10)] .* m, seg(rd, dc, 20) .* m};
            for k = use
                P = ie(k).P; r = ie(k).r; if isempty(r), r = 0; end
                if size(P, 1) > 60, C = P; else, C = zeros(0, 3); for j = 1:size(P, 1) - 1, C = [C; seg(P(j, :), P(j + 1, :), 15)]; end, if isempty(C), C = P; end, end %#ok<AGROW>
                for q = 1:3
                    d = min(pdist2(parts{q}, C), [], 'all') - rad(q) - r;
                    if d < best(k, q), best(k, q) = d; end
                end
            end
        end
    end
end
fprintf('surface gap, mm (worst over the sweep, both sides; need 15 + 25 heat for exhaust parts, 15 for intake):\n');
for k = use
    [g, q] = min(best(k, :)); if g < 120, fprintf('  %-44s %-8s gap %6.1f   (pushrod %6.1f, rocker %6.1f, damper %6.1f)\n', ie(k).name(1:min(end, 44)), lab{q}, g, best(k, 1), best(k, 2), best(k, 3)); end
end
fprintf('muffler axis: %s -> %s r %g; tail capsule 21 pts: %s\n', mat2str(round(ie(17).P(1, :))), mat2str(round(ie(17).P(end, :))), ie(17).r, mat2str(round(ie(21).P)));
fprintf('rear rocker pivot %s (mirror for the right side), damper eye %s, pushrod outer %s\n', mat2str(round(piv)), mat2str(round(dc)), mat2str(round(po0)));
