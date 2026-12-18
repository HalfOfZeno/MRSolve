function [g, info] = hostWindowG(c, hm, N, role, P, aux)
%HOSTWINDOWG Node-rule row for one mount on its host node(s) (17 Nov 2026, MR003; shadow runs/_dev/hosts).
% SSOT section 6 (FIRM): every load point on a node; the tab foot <= one tube OD from the node; the bolt 17.1-23 mm from
% the tube SURFACE (cornerConstraints tab: MM-5 head R 11.1 + 6 mm weld toe .. 23). A node has several tubes: the mount
% may sit on any of them, so the row is the best tube's worst term (g <= 0 feasible):
%   rho in [rHi + lo, rLo + hi]   (legal before and after an upsize)
%   a   in [-tol, 2 rLo]          (axial position of the tab foot from the node along the tube; tol = ISO 13920 B)
% role 'point': P = bolt centre (toe-link inner); rho, a of the foot of the perpendicular
% role 'pivot': P = [p1; p2] rocker axis ends (the two ears), aux = axis unit vector: each ear's plane (normal aux)
%                cuts a host tube at q; rho = |q - p_i|, a = q's position along the tube; g = the worse ear
% role 'damper': P = eye, aux = unit eye -> rocker: as point, plus the host tube BEHIND the eye ((f - P) . aux <= 0,
%                evaluateActuationR hostTab rule: the damper never sweeps into its own host)
% hm.hosts.(role) = cellstr of candidate nodes (best one wins); hm.tab = [lo hi]; hm.axTol
lo = hm.tab(1); hi = hm.tab(2); tol = hm.axTol; nodes = hm.hostNodes; g = inf; info = struct('node', '', 'tube', 0);
for jn = 1:numel(nodes)
    nm = nodes{jn}; n = N.(nm);
    hiN = hi; if strcmp(role, 'damper') && isfield(hm, 'tabDamper') && any(strcmp(hm.tabDamperNodes, nm)), hiN = hm.tabDamper(2); end   % 17 Nov (user): gusseted damper bracket at BX up to 40 mm
    k = find(strcmp({hm.tubes.a}, nm) | strcmp({hm.tubes.b}, nm));
    % 17 Nov 2026 (user: rule B): a rocker clevis is ONE bracket - its foot (the projection of the bearing mid-point on
    % the host tube) within one OD of the node, the axle 17.1-23 off the tube surface; the ears span the bearing freely.
    % role 'pivot' (rule A: each ear's plane cuts the tube within 1 OD) is kept for comparison as 'pivotA'.
    if strcmp(role, 'pivot'), role = 'point'; P = mean(P, 1); end
    if strcmp(role, 'pivotA'), role = 'pivot'; end
    if strcmp(role, 'pivot'), ears = P; else, ears = P(1, :); end
    ge = -inf(size(ears, 1), 1); gbest = inf(size(ears, 1), 1); tb = zeros(size(ears, 1), 1);
    for e = 1:size(ears, 1)
        X = ears(e, :);
        for j = k(:).'
            t = hm.tubes(j); far = N.(t.b); if strcmp(t.b, nm), far = N.(t.a); end
            w = far - n; L = norm(w); if L < 1, continue, end; u = w / L;   % 17 Nov: a band node can sit on its pickup (PB0 = PB): no tube
            switch role
                case 'pivot'
                    du = u * aux(:); if abs(du) < 0.1, gt = 100; else
                        a = ((X - n) * aux(:)) / du; q = n + a * u; rho = norm(q - X);
                        gt = max([t.rHi + lo - rho, rho - (t.rLo + hiN), a - 2 * t.rLo, -tol - a]); end
                otherwise
                    a = (X - n) * u.'; f = n + a * u; rho = norm(X - f);
                    gt = max([t.rHi + lo - rho, rho - (t.rLo + hiN), a - 2 * t.rLo, -tol - a]);
                    if strcmp(role, 'damper'), gt = max(gt, (f - X) * aux(:)); end
            end
            if gt < gbest(e), gbest(e) = gt; tb(e) = j; end
        end
    end
    gn = max(gbest);
    if gn < g, g = gn; info = struct('node', nm, 'tube', tb(:).'); end
end
end

