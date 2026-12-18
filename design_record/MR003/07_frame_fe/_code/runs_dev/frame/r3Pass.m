function P = r3Pass(I, o, keys, Kt)
%R3PASS r2 section 1 step 3 stiffness pass (17 Nov 2026, frame workstream): from the start set o, add the pool member
% with the best dK / dm (N m/deg per kg) until K >= Kt. Every pool member is screened first: its own tubes must clear
% the posed engine (15 + 2) and the IE rev C capsules (intake 15 + 3.2, exhaust 15 + 4.0), and it must add no
% crossing-without-a-node warning (bfeBuild).
if nargin < 4 || isempty(Kt), Kt = 1300; end
base = o; base.pool = {};
M0 = bfeModelR3(I.S, I.hpF, I.hpR, base); R0 = bfeR3Solve(M0, I.S, struct('clear', false)); lab0 = R0.F.lab;
ok = true(1, numel(keys)); why = repmat({''}, 1, numel(keys));
for k = 1:numel(keys)
    ok_ = base; ok_.pool = keys(k);
    try, Mk = bfeModelR3(I.S, I.hpF, I.hpR, ok_); catch err, ok(k) = false; why{k} = err.message; continue, end
    Rk = bfeR3Solve(Mk, I.S, struct('cloud', I.cloud, 'ie', I.ie, 'rearKO', I.rearKO));
    c = Rk.clear(~ismember(Rk.clear.member, lab0), :);
    if any(c.rearMargin_mm < 0), ok(k) = false; why{k} = sprintf('rear %.1f mm (%s)', min(c.rearMargin_mm), c.rearObject{find(c.rearMargin_mm == min(c.rearMargin_mm), 1)}); end
    if any(c.engineMargin_mm < 0), ok(k) = false; why{k} = sprintf('engine %.1f mm', min(c.engineMargin_mm)); end
    if any(c.ieMargin_mm < 0), ok(k) = false; why{k} = strtrim([why{k} sprintf(' IE %.1f mm (%s)', min(c.ieMargin_mm), c.ieCapsule{find(c.ieMargin_mm == min(c.ieMargin_mm), 1)})]); end
    if numel(Rk.warn) > numel(R0.warn), ok(k) = false; why{k} = strtrim([why{k} ' ' Rk.warn{end}]); end
end
P.screen = table(keys(:), ok(:), why(:), 'VariableNames', {'key', 'ok', 'why'});
cur = {}; K = R0.K; m = R0.mass; hist = {'start set', K, m, NaN, 0};
avail = ok;
while K < Kt && any(avail)
    effB = -inf; kB = 0; RB = [];
    for k = find(avail)
        o2 = base; o2.pool = [replaceGroup(cur, keys{k}), keys(k)];
        Rk = bfeR3Solve(bfeModelR3(I.S, I.hpF, I.hpR, o2), I.S, struct('clear', false));
        if Rk.K <= K + 1e-6, continue, end                    % only moves that add stiffness (no downgrades)
        eff = (Rk.K - K) / max(Rk.mass - m, 1e-6);
        if eff > effB, effB = eff; kB = k; RB = Rk; end
    end
    if kB == 0 || effB <= 0, break, end
    cur = [replaceGroup(cur, keys{kB}), keys(kB)]; avail(kB) = false;
    hist(end + 1, :) = {keys{kB}, RB.K, RB.mass, effB, RB.mass - m}; K = RB.K; m = RB.mass; %#ok<AGROW>
end
P.hist = cell2table(hist, 'VariableNames', {'added', 'K', 'mass', 'eff', 'dm'});
P.pool = cur; P.reached = K >= Kt;
o3 = base; o3.pool = cur; P.M = bfeModelR3(I.S, I.hpF, I.hpR, o3);
P.R = bfeR3Solve(P.M, I.S, struct('cloud', I.cloud, 'ie', I.ie, 'rearKO', I.rearKO));
end

function c = replaceGroup(c, k)
% exclusive groups: an N member and its C upgrade, the two cockpit X options
G = {{'floorX', 'floorXC'}, {'topX', 'topXC'}, {'cockpitFloorX', 'cockpitFloorXC'}, {'sisX', 'sisXN'}};
for g = 1:numel(G), if any(strcmp(G{g}, k)), c = c(~ismember(c, G{g})); end, end
end
