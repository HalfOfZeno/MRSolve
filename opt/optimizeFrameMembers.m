function R = optimizeFrameMembers(V, car, opts)
%OPTIMIZEFRAMEMEMBERS Tube size (and optional removal) for every member of the frame, legality and reliability first,
% then points (4 Nov 2026, MR004).
%
%   R = optimizeFrameMembers(V, car)          V: CAD variable set / file (cad/exportFrameVariables) or a frameMacroModel
%   R = optimizeFrameMembers(V, car, opts)
%     opts.family        'auto' (default: best of imperial and metric) | 'imperial' | 'metric' | 'any'
%     opts.maxSkus       distinct tube sizes allowed in the whole frame (default 4 - one order, few offcuts)
%     opts.SFstress      on the welded yield (default 1.5)      opts.SyWeld   180 MPa (FS T 3.2.4 / FSAE F.3.4.2.b)
%     opts.SFbuckling    on Euler buckling (default 2.0)        opts.Kbuckling 0.8 (welded ends, AISC fixed-pinned)
%     opts.pointsPerKg   FS points per kg of car mass (default 0.85, the MR003 surrogate)
%     opts.pointsPerNmPerDeg  FS points per N m/deg of car torsional stiffness (default 0.4 / 500, MR003 surrogate)
%     opts.Kscale        car K / FE K (default car.chassis.torsionalStiffness_NmPerDeg / FE K of the baseline sizes)
%     opts.topology      try removing non-mandated members (default true)
%     opts.cases / opts.LC  reuse loadCases / frameLoadCasesFE output
%   R   contract for the dashboard (viz/app/vizFrameMembers, vizFrameSkus):
%     .X .E (beam model), .members table (member, role, application, ruleClass, sku, od_mm, wall_mm, length_mm, mass_kg,
%     stressRatio, bucklingRatio, governingCase, energyShare, removed, mandatory), .skus table (sku, od_mm, wall_mm, count,
%     totalLength_m, stock6m), .mass_kg, .K_NmPerDeg (FE), .Kcar_NmPerDeg, .pointsDelta (vs baseline), .baseline (same
%     fields for the MR003 sizes), .family, .settings, .snaps (floating ends the CAD must close), .notes
% METHOD. (1) every member at the lightest tube its rule class allows (A / B / C, or any tube where no rule applies);
% (2) fully-stressed design: members over their stress or buckling limit step up until every load case passes;
% (3) points: a member is made heavier only if the stiffness it adds is worth more points than its mass costs, and
% lighter if the reverse (both from the lap-time surrogate's exchange rates); (4) optional removal of members no rule
% requires and no load point sits on; (5) the size list is merged down to maxSkus, cheapest merge first. Left / right
% pairs always share a size. Every step re-solves the whole frame (structure/frameFE.m, inertia relief).
% Teaching note: in torsion a space frame works like a box of triangles - members in the cockpit bay (SIS diagonal,
% upper SIS) carry most of the strain energy, so stiffness per kg is bought there, while posts and laterals are sized by
% the local pickup loads and nothing else.
if nargin < 3 || isempty(opts), opts = struct(); end
if isstruct(V) && isfield(V, 'E') && isfield(V, 'members'), FM = V; else, FM = frameMacroModel(V); end
st = struct('SFstress', getfield_or(opts, 'SFstress', 1.5), 'SyWeld', getfield_or(opts, 'SyWeld', 180), ...
    'SFbuckling', getfield_or(opts, 'SFbuckling', 2.0), 'Kbuckling', getfield_or(opts, 'Kbuckling', 0.8), 'E', 200e3);
cm = getfield_or(opts, 'pointsPerKg', 0.85); cK = getfield_or(opts, 'pointsPerNmPerDeg', 0.4 / 500);
maxSkus = getfield_or(opts, 'maxSkus', 4);
LC = getfield_or(opts, 'LC', []); mN = getfield_or(opts, 'nodeMass', []);
if isempty(LC), [LC, mN] = frameLoadCasesFE(car, FM, struct('cases', getfield_or(opts, 'cases', []))); end
M = FM.members; nM = height(M);
[grp, ~, gid] = unique(M.pair, 'stable'); nG = numel(grp);
gClass = cell(nG, 1); gRole = gClass; gMand = false(nG, 1); gRemovable = false(nG, 1);
for g = 1:nG
    k = find(gid == g, 1); gClass{g} = M.ruleClass{k}; gRole{g} = M.role{k}; gMand(g) = M.mandatory(k); gRemovable(g) = M.removable(k);
end
isEngG = strcmp(gRole, 'engine');
% members carrying a load point cannot be removed
loaded = false(nM, 1); ln = struct2cell(FM.loadNode); ln = [ln{:}];
for e = 1:size(FM.E, 1), if any(ismember(FM.E(e, :), ln)), loaded(FM.elMember(e)) = true; end, end
gLoaded = accumarray(gid, loaded, [nG 1]) > 0;
% ---- baseline: the MR003 sizes ----
base = containers.Map({'A', 'B', 'C', 'NS', '-'}, {[25 2.5], [25.4 1.6], [25.4 1.24], [25.4 1.24], [60 6]});
secB = zeros(nM, 2); for k = 1:nM, secB(k, :) = base(M.ruleClass{k}); end
feOpts = struct('nodeMass', mN + tubeNodeMass(FM, secB));
RB = frameFE(FM, secB, LC, feOpts);
Kscale = getfield_or(opts, 'Kscale', car.chassis.torsionalStiffness_NmPerDeg / RB.K_NmPerDeg);
fams = getfield_or(opts, 'family', 'auto');
if strcmp(fams, 'auto'), fams = {'imperial', 'metric'}; else, fams = {fams}; end
best = [];
for f = 1:numel(fams)
    Rf = runFamily(fams{f});
    if isempty(best) || Rf.points > best.points, best = Rf; end
    alt.(fams{f}) = struct('points', Rf.points, 'mass_kg', Rf.mass, 'K', Rf.K, 'skus', {Rf.skuList}); %#ok<STRNU>
end
% ---- outputs ----
R = report(best.sel, best.cat, best.FE, best.ratio, best.bratio, best.gov);
R.family = best.family; R.alternatives = alt;
Rb = report([], [], RB, [], [], []); R.baseline = Rb;
R.pointsDelta = -cm * (R.mass_kg - Rb.mass_kg) + cK * Kscale * (R.K_NmPerDeg - Rb.K_NmPerDeg);
R.Kcar_NmPerDeg = Kscale * R.K_NmPerDeg; R.Kscale = Kscale;
R.settings = st; R.settings.pointsPerKg = cm; R.settings.pointsPerNmPerDeg = cK; R.settings.maxSkus = maxSkus;
R.snaps = getfield_or(FM, 'snaps', table());
R.notes = best.notes;
R.FM = FM;

    % =================================================================================================================
    function Rf = runFamily(fam)
        cat = tubeCatalogue(struct('family', fam));
        allowed = cell(nG, 1);
        for gg = 1:nG
            switch gClass{gg}
                case 'A', ok = cat.classA; case 'B', ok = cat.classB; case 'C', ok = cat.classC; otherwise, ok = true(height(cat), 1);
            end
            allowed{gg} = find(ok);                    % sorted light -> heavy (tubeCatalogue sorts by kg/m)
        end
        notes = {};
        sel = zeros(nG, 1); for gg = 1:nG, if ~isEngG(gg), sel(gg) = allowed{gg}(1); end, end
        % (2) fully stressed: step up what fails
        [P, FE, ratio, bratio, gov] = evalSel(sel, cat);
        if getfield_or(opts, 'debug', false), fprintf('[%s] start: ok %d, sel zeros %d, P %.3f, max ratio %.2f\n', fam, FE.ok, nnz(sel == 0 & ~isEngG), P, max(ratio(~isEngG))); end
        for it = 1:60
            bad = find(max(ratio, bratio) > 1 & ~isEngG);
            if isempty(bad) && FE.ok, break, end
            if ~FE.ok
                notes{end + 1} = sprintf('FE not solvable at fully-stressed iteration %d', it); break %#ok<AGROW>
            end
            if getfield_or(opts, 'debug', false), fprintf('[%s] it %d: %d over, max %.2f\n', fam, it, numel(bad), max(max(ratio(bad), bratio(bad)))); end
            for gg = bad'
                a = allowed{gg}; i = find(a == sel(gg));
                % jump to the lightest tube whose capacity clears the overrun (section modulus / EI scale)
                need = max(ratio(gg), bratio(gg));
                cand = a(i + 1:end);
                if isempty(cand), notes{end + 1} = sprintf('%s: no catalogue tube passes (ratio %.2f)', grp{gg}, need); continue, end %#ok<AGROW>
                cap = max(cat.Z_mm3(cand) / cat.Z_mm3(sel(gg)), cat.I_mm4(cand) / cat.I_mm4(sel(gg)));
                j = find(cap >= need, 1); if isempty(j), j = numel(cand); end
                sel(gg) = cand(j);
            end
            [P, FE, ratio, bratio, gov] = evalSel(sel, cat);
        end
        % (3) points: up / down one member at a time while it pays
        for sweep = 1:6
            improved = false;
            for gg = find(~isEngG)'
                a = allowed{gg}; bestP = P; bestS = sel(gg);
                for s2 = a'
                    if s2 == sel(gg), continue, end
                    t2 = sel; t2(gg) = s2;
                    [P2, ~, r2, b2] = evalSel(t2, cat);
                    if all(max(r2(~isEngG), b2(~isEngG)) <= 1) && P2 > bestP + 1e-4, bestP = P2; bestS = s2; end
                end
                if bestS ~= sel(gg), sel(gg) = bestS; improved = true; [P, FE, ratio, bratio, gov] = evalSel(sel, cat); end
            end
            if ~improved, break, end
        end
        % (4) topology: remove members no rule needs and no load sits on, when that pays
        if getfield_or(opts, 'topology', true)
            for gg = find(gRemovable & ~gLoaded & ~isEngG)'
                t2 = sel; t2(gg) = -1;
                [P2, FE2, r2, b2] = evalSel(t2, cat);
                if FE2.ok && all(max(r2(~isEngG & t2 > 0), b2(~isEngG & t2 > 0)) <= 1) && P2 > P + 1e-3
                    sel = t2; [P, FE, ratio, bratio, gov] = evalSel(sel, cat);
                    notes{end + 1} = sprintf('removed %s (%s) - check the triangulation it gave in CAD', grp{gg}, gRole{gg}); %#ok<AGROW>
                end
            end
        end
        % (5) merge sizes down to maxSkus
        while numel(unique(sel(sel > 0))) > maxSkus
            used = unique(sel(sel > 0)); bestMerge = []; bestPm = -inf;
            for u1 = used'
                for u2 = used'
                    if u1 == u2 || cat.kgPerM(u2) < cat.kgPerM(u1), continue, end      % merge u1 into a heavier u2
                    t2 = sel; mv = find(sel == u1);
                    okAll = true; for gg = mv', if ~ismember(u2, allowed{gg}), okAll = false; end, end
                    if ~okAll, continue, end
                    t2(mv) = u2; [P2, ~, r2, b2] = evalSel(t2, cat);
                    if all(max(r2(~isEngG & t2 > 0), b2(~isEngG & t2 > 0)) <= 1) && P2 > bestPm, bestPm = P2; bestMerge = {u1, u2}; end
                end
            end
            if isempty(bestMerge), notes{end + 1} = sprintf('could not merge to %d sizes', maxSkus); break, end %#ok<AGROW>
            sel(sel == bestMerge{1}) = bestMerge{2};
            [P, FE, ratio, bratio, gov] = evalSel(sel, cat);
        end
        Rf = struct('sel', sel, 'cat', cat, 'FE', FE, 'ratio', ratio, 'bratio', bratio, 'gov', {gov}, 'points', P, ...
            'mass', FE.mass_kg, 'K', FE.K_NmPerDeg, 'family', fam, 'notes', {notes}, 'skuList', {cat.sku(unique(sel(sel > 0)))});
    end

    function [P, FE, ratio, bratio, gov] = evalSel(sel, cat)
        sec = nan(nM, 2);
        for k2 = 1:nM
            g2 = gid(k2);
            if isEngG(g2), sec(k2, :) = [60 6];
            elseif sel(g2) > 0, sec(k2, :) = [cat.od_mm(sel(g2)) cat.wall_mm(sel(g2))]; end
        end
        fo = struct('nodeMass', mN + tubeNodeMass(FM, sec));
        FE = frameFE(FM, sec, LC, fo);
        ratio = inf(nG, 1); bratio = inf(nG, 1); gov = repmat({''}, nG, 1);
        if ~FE.ok, P = -inf; return, end
        [rEl, bEl, cEl] = elementRatios(FE, st);
        for g2 = 1:nG
            e = find(ismember(FM.elMember, find(gid == g2)) & FE.alive);
            if isempty(e), ratio(g2) = 0; bratio(g2) = 0; continue, end
            [ratio(g2), i1] = max(rEl(e)); bratio(g2) = max(bEl(e));
            gov{g2} = LC(cEl(e(i1))).name;
        end
        P = -cm * FE.mass_kg + cK * Kscale * FE.K_NmPerDeg;
    end

    function Rr = report(sel, cat, FE, ratio, bratio, gov)
        if isempty(sel)   % baseline
            [rEl, bEl, cEl] = elementRatios(FE, st); sku = cell(nM, 1); od = zeros(nM, 1); wall = od;
            for k2 = 1:nM, s = secB(k2, :); od(k2) = s(1); wall(k2) = s(2); sku{k2} = sprintf('%gx%g', s(1), s(2)); end
            ratioM = zeros(nM, 1); bratioM = ratioM; govM = repmat({''}, nM, 1);
            for k2 = 1:nM
                e = find(FM.elMember == k2 & FE.alive); if isempty(e), continue, end
                [ratioM(k2), i1] = max(rEl(e)); bratioM(k2) = max(bEl(e)); govM{k2} = LC(cEl(e(i1))).name;
            end
            removed = false(nM, 1);
        else
            sku = cell(nM, 1); od = nan(nM, 1); wall = od; ratioM = zeros(nM, 1); bratioM = ratioM; govM = repmat({''}, nM, 1); removed = false(nM, 1);
            for k2 = 1:nM
                g2 = gid(k2);
                if isEngG(g2), sku{k2} = 'engine'; od(k2) = 60; wall(k2) = 6;
                elseif sel(g2) < 0, sku{k2} = 'removed'; removed(k2) = true;
                else, sku{k2} = cat.sku{sel(g2)}; od(k2) = cat.od_mm(sel(g2)); wall(k2) = cat.wall_mm(sel(g2)); end
                ratioM(k2) = ratio(g2); bratioM(k2) = bratio(g2); govM{k2} = gov{g2};
            end
        end
        % strain-energy share in torsion (where the stiffness lives)
        es = energyShare(FM, [od wall]);
        Rr.X = FM.X; Rr.E = FM.E; Rr.elMember = FM.elMember; Rr.lab = M.name(FM.elMember);   % per-element member label (viz)
        Rr.members = table(M.name, M.role, M.application, M.ruleClass, sku, od, wall, M.length_mm, FE.memberMass_kg, ratioM, bratioM, govM, es, removed, M.mandatory, ...
            'VariableNames', {'member', 'role', 'application', 'ruleClass', 'sku', 'od_mm', 'wall_mm', 'length_mm', 'mass_kg', 'stressRatio', 'bucklingRatio', 'governingCase', 'energyShare', 'removed', 'mandatory'});
        real = ~strcmp(sku, 'engine') & ~removed;
        [u, ~, iu] = unique(sku(real));
        cnt = accumarray(iu, 1); len = accumarray(iu, M.length_mm(real)) / 1000;
        odu = accumarray(iu, od(real), [], @max); wu = accumarray(iu, wall(real), [], @max);
        Rr.skus = table(u, odu, wu, cnt, len, ceil(len * 1.1 / 6), 'VariableNames', {'sku', 'od_mm', 'wall_mm', 'count', 'totalLength_m', 'stock6m'});
        Rr.mass_kg = FE.mass_kg; Rr.K_NmPerDeg = FE.K_NmPerDeg; Rr.FE = rmfield(FE, 'elForce');
    end
end

% =====================================================================================================================
function [rEl, bEl, cEl] = elementRatios(FE, st)
% per element: worst combined stress / allowable and buckling ratio over the cases
nE = numel(FE.A); nC = size(FE.tension, 2);
sAll = st.SyWeld / st.SFstress;
Z = FE.I ./ (FE.D / 2);
sig = abs(FE.tension) ./ FE.A + FE.bending ./ Z; tau = FE.torque ./ (2 * Z);
vm = sqrt(sig.^2 + 3 * tau.^2) / sAll;
Pcr = pi^2 * st.E * FE.I ./ (st.Kbuckling * FE.L).^2 / st.SFbuckling;
bk = max(-FE.tension, 0) ./ Pcr;
vm(~FE.alive | FE.isEngine, :) = 0; bk(~FE.alive | FE.isEngine, :) = 0;
[rEl, cEl] = max(vm, [], 2); bEl = max(bk, [], 2);
if nC == 0, rEl = zeros(nE, 1); bEl = rEl; cEl = ones(nE, 1); end
end

function m = tubeNodeMass(FM, sec)
X = FM.X; E = FM.E; mm = FM.elMember;
D = sec(mm, 1); t = sec(mm, 2); eng = strcmp(FM.members.role(mm), 'engine');
A = pi / 4 * (D.^2 - (D - 2 * t).^2); A(~isfinite(A) | eng) = 0;
L = vecnorm(X(E(:, 2), :) - X(E(:, 1), :), 2, 2); me = 7.85e-6 * A .* L;
m = accumarray([E(:, 1); E(:, 2)], [me; me] / 2, [size(X, 1) 1]);
end

function es = energyShare(FM, sec)
% torsion strain-energy share per member (re-uses frameFE's torsion case through a unit load set)
LC0 = struct('name', {}, 'F', {});
FE = frameFE(FM, sec, LC0, struct('torsion', true));
es = zeros(height(FM.members), 1);
if ~FE.ok || ~isfield(FE, 'torsionEnergy'), return, end
es = accumarray(FM.elMember, FE.torsionEnergy, [height(FM.members) 1]); es = es / max(sum(es), eps);
end
