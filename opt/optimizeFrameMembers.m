function R = optimizeFrameMembers(V, car, opts)
%OPTIMIZEFRAMEMEMBERS Tube size (and optional removal / mount bracing) for every member of the frame, legality and
% reliability first, then points (4 Nov 2026, MR004).
%
%   R = optimizeFrameMembers(V, car)          V: CAD variable set / file (cad/exportFrameVariables) or a frameMacroModel
%   R = optimizeFrameMembers(V, car, opts)
%     opts.family        'auto' (default: best of imperial and metric) | 'imperial' | 'metric' | 'any'
%     opts.maxSkus       distinct tube sizes allowed in the whole frame (default 6); opts.mergeTol_pts (0.25): any size merge
%                        cheaper than this is taken anyway (fewer sizes to buy and stock)
%     opts.SFstress      on the welded yield, RECURRING lap-sim cases (default 1.5)   opts.SyWeld 180 MPa (FS T 3.2.4 / F.3.4.2.b)
%     opts.SFdesign      on the welded yield, RARE design cases - 3 g bump, 3 g + 2 g curb (default 1.15)
%                        Two tiers (4 Nov 2026): the lap-sim peaks recur every lap, so their allowable is a fatigue one -
%                        180 / 1.5 = 120 MPa matches IIW FAT 71 welded joints at ~5e4 fully reversed peak cycles (about two
%                        seasons); the bump / curb cases are rare limit loads that already carry their dynamic factor (3 g,
%                        2 g), so they only must not yield: 180 / 1.15 (the FAR 25.625 fitting factor for joints / model)
%     opts.SFbuckling    on Euler buckling (default 2.0)        opts.Kbuckling 0.8 (welded ends, AISC fixed-pinned)
%     opts.pointsPerKg   FS points per kg of car mass (default 0.85, the MR003 surrogate)
%     opts.pointsPerNmPerDeg  FS points per N m/deg of car torsional stiffness (default 0.4 / 500, MR003 surrogate)
%     opts.Kscale        car K / FE K (default car.chassis.torsionalStiffness_NmPerDeg / FE K of the baseline sizes)
%     opts.topology      try removing non-mandated members (default true)
%     opts.mountBraces   brace-or-upsize mount synthesis (default true; opts.braceOpts -> addBraceCandidates)
%     opts.cases / opts.LC  reuse loadCases / frameLoadCasesFE output
%   R   contract for the dashboard (viz/app/vizFrameMembers, vizFrameSkus):
%     .X .E (beam model, unused brace candidates dropped), .lab (member label per element), .members table (member,
%     role, application, ruleClass, sku, od_mm, wall_mm, length_mm, mass_kg, stressRatio, bucklingRatio, governingCase,
%     energyShare, removed, mandatory, brace), .skus table (sku, od_mm, wall_mm, count, totalLength_m, stock6m),
%     .mass_kg, .K_NmPerDeg (FE), .Kcar_NmPerDeg, .pointsDelta (vs baseline), .baseline, .family, .settings,
%     .snaps (floating ends the CAD must close), .braces (the added mount braces), .mountFlags (load points still off a
%     node / far off their tube - brackets for the CAD), .notes, .FM (the full model with every candidate)
% METHOD. (1) every member at the lightest tube its rule class allows (A / B / C, or any tube where no rule applies);
% (2) fully-stressed design: members over their stress or buckling limit step to the lightest tube whose section
% modulus / second moment clears the overrun (the strongest one when none does - that member is then "stuck");
% (2b) mount synthesis: a load point that lands mid-tube bends that tube with the pickup load; a short brace from the
% tab foot to a frame junction (a candidate "ground structure", addBraceCandidates) turns it into a node. Braces are
% added greedily while each one removes a stuck member or buys points (lighter frame after re-running step 2 from the
% legal-lightest start);
% (3) points: a member is made heavier only if the stiffness it adds is worth more points than its mass costs, and
% lighter if the reverse (both from the lap-time surrogate's exchange rates); a brace may also be dropped;
% (4) optional removal of members no rule requires and no load point sits on; (5) the size list is merged down to
% maxSkus, cheapest merge first. Left / right pairs always share a size. Every step re-solves the whole frame
% (structure/frameFE.m, inertia relief) and never lets a member's limit ratio rise above max(1, its current value).
% Teaching note: in torsion a space frame works like a box of triangles - members in the cockpit bay (SIS diagonal,
% upper SIS) carry most of the strain energy, so stiffness per kg is bought there, while posts and laterals are sized by
% the local pickup loads. A pickup mid-tube is a beam in bending (M ~ F L / 8), a pickup at a node is a truss joint
% (members in tension / compression): the brace is how a frame designer moves the load from the first to the second.
if nargin < 3 || isempty(opts), opts = struct(); end
if isstruct(V) && isfield(V, 'E') && isfield(V, 'members'), FM = V; else, FM = frameMacroModel(V); end
% settings: opts > car.structure.frame (the app's frame settings) > defaults (4 Nov 2026 review: the car's settings never
% reached the optimiser)
cf = struct(); try, cf = getfield_or(car.structure, 'frame', struct()); catch, end
gs = @(n, d) getfield_or(opts, n, getfield_or(cf, n, d));
fat = getfield_or(opts, 'fatigue', []);
% with the lap-spectrum fatigue check on, the recurring peak cases only must not yield at limit load (fitting factor 1.15,
% FAR 25.625); fatigue is checked separately (fatigueRatios). Without it, 1.5 stands for fatigue as before.
sf0 = 1.5; if ~isempty(fat), sf0 = gs('SFdesign', 1.15); end
st = struct('SFstress', gs('SFstress', sf0), 'SFdesign', gs('SFdesign', 1.15), 'SyWeld', gs('SyWeld', 180), ...
    'SFbuckling', gs('SFbuckling', 2.0), 'Kbuckling', gs('Kbuckling', 0.8), 'E', 200e3);
cm = getfield_or(opts, 'pointsPerKg', 0.85); cK = getfield_or(opts, 'pointsPerNmPerDeg', 0.4 / 500);
maxSkus = gs('maxSkus', 6); mergeTol = getfield_or(opts, 'mergeTol_pts', 0.25); dbg = getfield_or(opts, 'debug', false);
LC = getfield_or(opts, 'LC', []); mN = getfield_or(opts, 'nodeMass', []);
if isempty(LC), [LC, mN] = frameLoadCasesFE(car, FM, struct('cases', getfield_or(opts, 'cases', []))); end
nLC = numel(LC); LCall = LC;                              % static cases first, then the fatigue basis (kind 'unit')
if ~isempty(fat), LCall = [LC(:).', fat.LCunit(:).']; end
if ~ismember('optional', FM.members.Properties.VariableNames)
    FM.members.optional = false(height(FM.members), 1); FM.members.host = repmat({''}, height(FM.members), 1);
end
braceTable = table();
if getfield_or(opts, 'mountBraces', true)
    bo0 = getfield_or(opts, 'braceOpts', struct()); if ~isfield(bo0, 'linkSegs'), bo0.linkSegs = actuationLinkSegs(car); end
    [FM, braceTable] = addBraceCandidates(FM, LC, bo0);
end
M = FM.members; nM = height(M);
[grp, ~, gid] = unique(M.pair, 'stable'); nG = numel(grp);
gClass = cell(nG, 1); gRole = gClass; gMand = false(nG, 1); gRemovable = false(nG, 1); gOpt = false(nG, 1); gHost = zeros(nG, 1);
for g = 1:nG
    k = find(gid == g, 1); gClass{g} = M.ruleClass{k}; gRole{g} = M.role{k}; gMand(g) = M.mandatory(k); gRemovable(g) = M.removable(k);
    gOpt(g) = M.optional(k);
end
gHostList = cell(nG, 1);
for g = find(gOpt)'
    hs = strsplit(M.host{find(gid == g, 1)}, '|'); gHostList{g} = find(ismember(grp, hs));
    if ~isempty(gHostList{g}), gHost(g) = gHostList{g}(1); end
end
isEngG = strcmp(gRole, 'engine');
% members carrying a load point cannot be removed
loaded = false(nM, 1); ln = struct2cell(FM.loadNode); ln = [ln{:}];
for ie = 1:size(FM.E, 1), if any(ismember(FM.E(ie, :), ln)), loaded(FM.elMember(ie)) = true; end, end
gLoaded = accumarray(gid, loaded, [nG 1]) > 0;
% ---- baseline: the MR003 sizes (no braces) ----
base = containers.Map({'A', 'B', 'C', 'NS', '-'}, {[25 2.5], [25.4 1.6], [25.4 1.24], [25.4 1.24], [60 6]});
secB = zeros(nM, 2); for k = 1:nM, secB(k, :) = base(M.ruleClass{k}); end
secB(M.optional, :) = NaN;
feOpts = struct('nodeMass', mN + tubeNodeMass(FM, secB));
RB = frameFE(FM, secB, LCall, feOpts);
fatNeq = nan(size(FM.E, 1), 16);   % equivalent cycles of each fibre's largest range, per history (fatigueRatios)
Kscale = getfield_or(opts, 'Kscale', car.chassis.torsionalStiffness_NmPerDeg / RB.K_NmPerDeg);
fams = getfield_or(opts, 'family', 'auto');
if strcmp(fams, 'auto'), fams = {'imperial', 'metric'}; else, fams = {fams}; end
best = [];
for f = 1:numel(fams)
    Rf = runFamily(fams{f});
    if isempty(best) || better(Rf.stuck, Rf.points, best.stuck, best.points), best = Rf; end
    alt.(fams{f}) = struct('points', Rf.points, 'mass_kg', Rf.mass, 'K', Rf.K, 'skus', {Rf.skuList}, 'stuck', nnz(Rf.stuck)); %#ok<STRNU>
end
% ---- outputs ----
R = report(best.sel, best.cat, best.FE, best.ratio, best.bratio, best.gov);
R.family = best.family; R.alternatives = alt;
Rb = report([], [], RB, [], [], []); R.baseline = Rb;
R.pointsDelta = -cm * (R.mass_kg - Rb.mass_kg) + cK * Kscale * (R.K_NmPerDeg - Rb.K_NmPerDeg);
R.Kcar_NmPerDeg = Kscale * R.K_NmPerDeg; R.Kscale = Kscale;
R.settings = st; R.settings.pointsPerKg = cm; R.settings.pointsPerNmPerDeg = cK; R.settings.maxSkus = maxSkus;
R.snaps = getfield_or(FM, 'snaps', table());
if ~isempty(braceTable)
    on = ismember(braceTable.pair, grp(best.sel > 0)); R.braces = braceTable(on, :); R.braceCandidates = braceTable;   % adopted optional braces AND forced pickup-node mounts (MR005-F)
else
    R.braces = table(); R.braceCandidates = table();
end
R.mountFlags = mountFlags(FM, LC, best);
if ~isempty(fat)
    R.fatigue = struct('designLife_km', fat.designLife_km, 'nLapsLife', fat.nLapsLife, 'detail', getfield_or(fat, 'detail', ''), ...
        'DsigmaC_MPa', fat.FAT, 'm', fat.m, 'gammaMf', getfield_or(fat, 'gammaMf', 1), 'Dallow', fat.Dallow, 'samples', size(fat.C, 1));
end
R.stuck = grp(best.stuck);
R.notes = unique(best.notes, 'stable');
R.FM = FM;

    % =================================================================================================================
    function Rf = runFamily(fam)
        % tier-1 sizes only by default (stocked by most suppliers; the tier-2 1.125 / 1.375 in ODs multiplied the sizes and
        % the notcher dies in the MR004 dry run) - opts.maxTier 2 opens them
        cat = tubeCatalogue(struct('family', fam, 'maxTier', getfield_or(opts, 'maxTier', 1)));
        allowed = cell(nG, 1);
        for gg = 1:nG
            switch gClass{gg}
                case 'A', ok = cat.classA; case 'B', ok = cat.classB; case 'C', ok = cat.classC; otherwise, ok = true(height(cat), 1);
            end
            % a member no rule requires ('structural' role, not mandatory: FH / floor / rear laterals, X-braces, struts) may be
            % any tube - below Size C it is Non Structural Tubing, ignored for rule compliance (FSAE F.3.3, FS T 3.2.5), so it
            % must not be counted for any rule's triangulation (checkFrameRules does not) (4 Nov 2026)
            if ~gMand(gg) && strcmp(gRole{gg}, 'structural') && getfield_or(opts, 'optionalAsNS', true), ok = true(height(cat), 1); end
            % opts.odMax (5 Nov 2026, MR005-F): struct('name', {member pairs}, 'od', [max OD mm]) - a pickup host may not grow
            % past the OD that keeps its tab (hole centre to tube SURFACE) inside the hardware window: the corner solve placed
            % the hardpoints for a 25.4 mm host, and upsizing to 31.75 took 3.2 mm off every tab (fallback R2: 12 of 36 in
            % window). Kept only where some tube of the class survives the cap; a member stuck under it needs a node move.
            om = getfield_or(opts, 'odMax', []);
            if ~isempty(om)
                jm = find(strcmp(om.name, grp{gg}), 1);
                if ~isempty(jm)
                    okc = ok & cat.od_mm <= om.od(jm) + 0.01;
                    if isfield(om, 'odMin'), okc = okc & cat.od_mm >= om.odMin(jm) - 0.01; end   % tab <= 23 on its host
                    if ~any(okc), okc = ok & cat.od_mm <= om.od(jm) + 0.01; end                 % floor unreachable: cap only
                    if any(okc), ok = okc; end
                end
            end
            allowed{gg} = find(ok);                    % sorted light -> heavy (tubeCatalogue sorts by kg/m)
        end
        notes = {};
        startSel = @(en) arrayfun(@(gg) pick0(gg, en), (1:nG)');
        % (1) + (2): legal-lightest, then fully stressed
        en = false(nG, 1);
        [sel, P, FE, ratio, bratio, gov, stuck] = fullyStressed(startSel(en), cat, allowed);
        if dbg, fprintf('[%s] fully stressed: %.2f kg, K %.0f, P %.3f, stuck %d (%s)\n', fam, FE.mass_kg, FE.K_NmPerDeg, P, nnz(stuck), strjoin(grp(stuck), ', ')); end
        % (2b) mount synthesis: greedy brace additions
        if any(gOpt)
            for pass = 1:16
                upsized = false(nG, 1);
                for gg = find(sel > 0 & ~isEngG)', upsized(gg) = sel(gg) ~= allowed{gg}(1); end
                hostBad = stuck | upsized;
                cands = find(gOpt & ~en & gHost > 0); cands = cands(arrayfun(@(cg) any(hostBad(gHostList{cg})), cands));
                bestC = 0; bS = stuck; bP = P; bst = [];
                ov = @(r, b, s) sum(max(0, max(r(s > 0 & ~isEngG), b(s > 0 & ~isEngG)) - 1));   % total overload of the active members
                bOv = ov(ratio, bratio, sel); lim0 = limits(ratio, bratio, sel);
                for cg = cands'
                    en2 = en; en2(cg) = true;
                    [s2, P2, FE2, r2, b2, g2, k2] = fullyStressed(startSel(en2), cat, allowed);
                    if ~FE2.ok, continue, end
                    % (MR005-F) a member that passes must keep passing; a stuck member may move as long as the TOTAL overload
                    % falls - the old "no member may rise" rule rejected every brace once a few members were stuck (one more stuck
                    % member always rose a little), so no brace was ever adopted in MR005
                    actP = s2 > 0 & ~isEngG & lim0 <= 1; adm2 = all(max(r2(actP), b2(actP)) <= 1 + 1e-6); ov2 = ov(r2, b2, s2);
                    if dbg, fprintf('[%s] cand %s: stuck %d -> %d (%s), P %.3f -> %.3f, admissible %d\n', fam, grp{cg}, nnz(stuck), nnz(k2), strjoin(grp(k2)', ','), P, P2, adm2); end
                    imp = nnz(k2) < nnz(bS) || (nnz(k2) == nnz(bS) && (ov2 < bOv - 0.01 || (abs(ov2 - bOv) <= 0.01 && P2 > bP + 1e-3)));
                    if dbg, fprintf('      overload %.3f -> %.3f, improves %d\n', bOv, ov2, imp); end
                    if imp && adm2
                        bestC = cg; bS = k2; bP = P2; bst = {s2, P2, FE2, r2, b2, g2, k2}; bOv = ov2;
                    end
                end
                if bestC == 0, break, end
                en(bestC) = true; [sel, P, FE, ratio, bratio, gov, stuck] = bst{:};
                notes{end + 1} = sprintf('mount brace %s added (host %s): frame %.2f kg, stuck %d', grp{bestC}, grp{gHost(bestC)}, FE.mass_kg, nnz(stuck)); %#ok<AGROW>
                if dbg, fprintf('[%s] %s\n', fam, notes{end}); end
            end
        end
        % (3) points: up / down one member at a time while it pays; braces may be dropped
        pointsSweep(6);
        % (4) topology: remove members no rule needs and no load sits on, when that pays
        if getfield_or(opts, 'topology', true)
            % opts.topologyLoaded (4 Nov 2026, MR005-F, pickup-first): a member carrying pickups may go once its load points
            % are held by braces (the FE then has no mechanism and every ratio stays admissible); opts.viewCheck(FM, active)
            % must still pass (FS T 3.11.5 side-view triangulation, rules/frameViewTriangulation)
            topoL = getfield_or(opts, 'topologyLoaded', false); vck = getfield_or(opts, 'viewCheck', []);
            for gg = find(gRemovable & (~gLoaded | topoL) & ~isEngG & ~gOpt)'
                t2 = sel; t2(gg) = -1; lim = limits(ratio, bratio, sel);
                [P2, FE2, r2, b2] = evalSel(t2, cat);
                if FE2.ok && admissible(r2, b2, t2, lim) && P2 > P + 1e-3 && (isempty(vck) || vck(FM, t2(gid(FM.elMember)) > 0))
                    sel = t2; [P, FE, ratio, bratio, gov] = evalSel(sel, cat);
                    notes{end + 1} = sprintf('removed %s (%s) - check the triangulation it gave in CAD', grp{gg}, gRole{gg}); %#ok<AGROW>
                end
            end
        end
        % (5) size set: drop one size at a time - every member re-sized (fully stressed) within the sizes left, the drop that
        % keeps the most points first - until at most maxSkus remain, then any further drop that costs < mergeTol points.
        % (A merge-into-the-next-heavier rule cost 4-9 kg in the MR004 dry runs: it can never move a member to a lighter
        % size of another OD that the new set still offers.)
        while true
            used = unique(sel(sel > 0)); if numel(used) <= 1, break, end
            bestDrop = []; bestPd = -inf; bestState = {};
            % the reference: the CURRENT size set restarted the same way (fully stressed from its lightest, no sweep), so a
            % drop is compared like for like (4 Nov 2026 review: it was compared against the swept state)
            act0 = find(sel > 0 & ~isEngG); sr = sel; for gg = act0', sr(gg) = allowed{gg}(1); end
            [~, Pref] = fullyStressed(sr, cat, allowed);
            for u1 = used'
                keepS = setdiff(used, u1);
                al2 = cellfun(@(a) a(ismember(a, keepS)), allowed, 'UniformOutput', false);
                act = find(sel > 0 & ~isEngG);
                if any(cellfun(@isempty, al2(act))), continue, end            % a rule class would have no size left
                s0 = sel; for gg = act', s0(gg) = al2{gg}(1); end
                [s2, P2, FE2, r2, b2, g2, k2] = fullyStressed(s0, cat, al2);
                if ~FE2.ok || nnz(k2) > nnz(stuck) || ~admissible(r2, b2, s2, limits(ratio, bratio, sel)), continue, end
                if P2 > bestPd, bestPd = P2; bestDrop = u1; bestState = {s2, P2, FE2, r2, b2, g2, k2, al2}; end
            end
            if isempty(bestDrop)
                if numel(used) > maxSkus, notes{end + 1} = sprintf('could not reduce to %d sizes', maxSkus); end %#ok<AGROW>
                break
            end
            if numel(used) <= maxSkus && bestPd < Pref - mergeTol, break, end   % no cheap drop left
            [sel, P, FE, ratio, bratio, gov, stuck, allowed] = bestState{:};
            if dbg, fprintf('[%s] dropped %s: %d sizes, %.2f kg, P %.3f\n', fam, cat.sku{bestDrop}, numel(used) - 1, FE.mass_kg, P); end
        end
        % (6) a last points sweep inside the size set
        pointsSweep(3);
        % (7) fatigue: recount every fibre's spectrum on the final sizes and fix any member that no longer passes
        if ~isempty(fat), fatNeq(:) = NaN; [sel, P, FE, ratio, bratio, gov, stuck] = fullyStressed(sel, cat, allowed); end
        stuck = max(ratio, bratio) > 1 + 1e-6 & sel > 0 & ~isEngG;
        for gg = find(stuck)', notes{end + 1} = sprintf('%s: no catalogue tube passes (ratio %.2f, %s) - needs a node / bracket change', grp{gg}, max(ratio(gg), bratio(gg)), gov{gg}); end %#ok<AGROW>
        Rf = struct('sel', sel, 'cat', cat, 'FE', FE, 'ratio', ratio, 'bratio', bratio, 'gov', {gov}, 'points', P, 'stuck', stuck, ...
            'mass', FE.mass_kg, 'K', FE.K_NmPerDeg, 'family', fam, 'notes', {notes}, 'skuList', {cat.sku(unique(sel(sel > 0)))});

        function s = pick0(gg, en)
            if isEngG(gg), s = 0; elseif gOpt(gg) && ~en(gg), s = -1; else, s = allowed{gg}(1); end
        end

        function pointsSweep(nSw)
            % one member at a time, a few sizes up / down (or a brace dropped), kept when it buys points and no member's
            % limit ratio rises above max(1, its current value)
            for sweep = 1:nSw
                improved = false;
                for gg = find(~isEngG & (sel > 0 | gOpt & en))'
                    a = allowed{gg}; i0 = find(a == sel(gg)); if isempty(i0), i0 = 1; end
                    opt = a(max(1, i0 - 4):min(numel(a), i0 + 4))'; if gOpt(gg), opt = [opt, -1]; end %#ok<AGROW>
                    bestP = P; bestS = sel(gg); lim = limits(ratio, bratio, sel);
                    for s2 = opt
                        if s2 == sel(gg), continue, end
                        t2 = sel; t2(gg) = s2;
                        [P2, ~, r2, b2] = evalSel(t2, cat);
                        if admissible(r2, b2, t2, lim) && P2 > bestP + 1e-4, bestP = P2; bestS = s2; end
                    end
                    if bestS ~= sel(gg), sel(gg) = bestS; improved = true; [P, FE, ratio, bratio, gov] = evalSel(sel, cat); end
                end
                if ~improved, break, end
            end
        end
    end

    function [sel, P, FE, ratio, bratio, gov, stuck] = fullyStressed(sel, cat, allowed)
        [P, FE, ratio, bratio, gov] = evalSel(sel, cat); stuck = false(nG, 1);
        for it = 1:40
            if ~FE.ok, break, end
            bad = find(max(ratio, bratio) > 1 & sel > 0 & ~isEngG & ~stuck);
            if isempty(bad), break, end
            fCur = []; if ~isempty(fat), fCur = fatigueRatios(FE); end
            for gg = bad'
                a = allowed{gg}; cur = sel(gg);
                rc = arrayfun(@(j) candidateRatio(gg, j, FE, cat, [], fCur), a);
                ok = rc <= 1;
                if any(ok)
                    j = a(find(ok, 1));                                   % lightest tube that clears the overrun
                else
                    [~, ib] = min(rc); j = a(ib);
                    if j == cur, stuck(gg) = true; continue, end          % already the strongest: geometry must change
                end
                sel(gg) = j;
            end
            [P, FE, ratio, bratio, gov] = evalSel(sel, cat);
        end
        stuck = stuck | (max(ratio, bratio) > 1 + 1e-6 & sel > 0 & ~isEngG);
    end

    function lim = limits(ratio, bratio, sel)
        lim = max(1, max(ratio, bratio)); lim(sel <= 0) = 1;
    end

    function ok = admissible(r2, b2, t2, lim)
        act = t2 > 0 & ~isEngG;
        ok = all(max(r2(act), b2(act)) <= lim(act) + 1e-6);
    end

    function fEl = fatigueRatios(FE)
        % welded-joint fatigue (4 Nov 2026 review): every fibre (2 ends x 8 points round the section) of every live element
        % gets its stress history = C * u (frameFatigueSpectrum: the lap samples on the unit-case basis), its largest range
        % against the allowable range for its equivalent cycle count - Miner on a single-slope S-N curve:
        % N_eq = sum n_i (ds_i / ds_max)^m (rainflow, counted once per fibre and kept: the spectrum's shape barely moves
        % with the tube sizes, its level does), ds_allow = (ds_C / gamma_Mf) (2e6 D / (N_eq life)) ^ (1/m)
        nE2 = size(FE.elForce, 1); fEl = zeros(nE2, 1);
        if size(fatNeq, 1) < nE2, fatNeq(end + 1:nE2, :) = NaN; end
        iu = nLC + (1:numel(fat.LCunit)); al = find(FE.alive & ~FE.isEngine); nA = numel(al);
        if nA == 0, return, end
        ef = FE.elForce(al, :, iu);
        A0 = FE.A(al); Z0 = FE.I(al) ./ (FE.D(al) / 2);
        Nn = reshape(ef(:, 7, :), nA, []);
        th = (0:7) * pi / 4; Uc = zeros(nA, numel(iu), 16);
        for en = 1:2
            My = reshape(ef(:, 5 + 6 * (en - 1), :), nA, []); Mz = reshape(ef(:, 6 + 6 * (en - 1), :), nA, []);
            for kq = 1:8, Uc(:, :, 8 * (en - 1) + kq) = Nn ./ A0 + (My * sin(th(kq)) - Mz * cos(th(kq))) ./ Z0; end
        end
        U2 = reshape(permute(Uc, [2 1 3]), numel(iu), []);      % column = element (fastest) x fibre
        H = fat.C * U2;
        rg = reshape(max(H, [], 1) - min(H, [], 1), nA, 16);
        Nq = fatNeq(al, :); miss = isnan(Nq);
        if any(miss(:))
            [ia, jf] = find(miss);
            for q = 1:numel(ia), Nq(ia(q), jf(q)) = neqOf(H(:, (jf(q) - 1) * nA + ia(q)), fat.m); end
            fatNeq(al, :) = Nq;
        end
        Nlife = Nq / fat.lapsInHistory * fat.nLapsLife;
        % detail category per element END: EN 1993-1-9 Table 8.7 (CHS gap joints) runs from fat.FAT at a chord / brace wall
        % ratio t0/ti = 1 to 2 x fat.FAT at t0/ti >= 2 (a thin brace on a thick hoop), t0 = the thickest OTHER member at
        % that node; a node with no other member (a tab foot) keeps fat.FAT
        dsC = fat.FAT * ones(nA, 2);
        if getfield_or(fat, 'wallRatio', true)
            Ee = FM.E(al, :); live = FE.alive & ~FE.isEngine; tw = FE.t(:);
            for en = 1:2
                for q = 1:nA
                    nq = Ee(q, en); oe = find(any(FM.E == nq, 2) & live & FM.elMember ~= FM.elMember(al(q)));
                    if ~isempty(oe), dsC(q, en) = fat.FAT * (1 + min(max(max(tw(oe)) / tw(al(q)) - 1, 0), 1)); end
                end
            end
        end
        dsC = [repmat(dsC(:, 1), 1, 8), repmat(dsC(:, 2), 1, 8)];
        dsa = dsC / getfield_or(fat, 'gammaMf', 1) .* (2e6 * fat.Dallow ./ max(Nlife, eps)) .^ (1 / fat.m);
        r = rg ./ dsa; r(~isfinite(r)) = 0;
        fEl(al) = max(r, [], 2);
    end

    function r = candidateRatio(gg, j, FE, cat, rCur, fCur)
        % the group's limit ratio with tube j and the CURRENT element forces (4 Nov 2026 review: scaling the whole ratio by
        % the section modulus over-bought axial members, e.g. 1.250 x 0.065 where 1.000 x 0.065 passes); the fatigue ratio
        % scales with the section modulus (bending-dominated ranges)
        e = find(ismember(FM.elMember, find(gid == gg)) & FE.alive);
        if isempty(e), r = 0; return, end
        D = cat.od_mm(j); t = cat.wall_mm(j); d = D - 2 * t; A = pi / 4 * (D^2 - d^2); I = pi / 64 * (D^4 - d^4); Z = I / (D / 2);
        F2 = FE; F2.A = repmat(A, size(FE.A)); F2.I = repmat(I, size(FE.I)); F2.D = repmat(D, size(FE.D));
        F2.tension = FE.tension(e, :); F2.bending = FE.bending(e, :); F2.torque = FE.torque(e, :);
        F2.A = F2.A(e); F2.I = F2.I(e); F2.D = F2.D(e); F2.L = FE.L(e); F2.alive = FE.alive(e); F2.isEngine = FE.isEngine(e);
        if isfield(FE, 'Lb'), F2.Lb = FE.Lb(e); end
        [rs, rb] = elementRatios(F2, st, LCall, nLC);
        Zc = FE.I(e) ./ (FE.D(e) / 2);
        rf = 0; if ~isempty(fat), rf = max(fCur(e) .* Zc / Z); end
        r = max([rs; rb; rf]);
    end

    function [P, FE, ratio, bratio, gov] = evalSel(sel, cat)
        sec = nan(nM, 2);
        for k2 = 1:nM
            g2 = gid(k2);
            if isEngG(g2), sec(k2, :) = [60 6];
            elseif sel(g2) > 0, sec(k2, :) = [cat.od_mm(sel(g2)) cat.wall_mm(sel(g2))]; end
        end
        fo = struct('nodeMass', mN + tubeNodeMass(FM, sec));
        FE = frameFE(FM, sec, LCall, fo);
        ratio = inf(nG, 1); bratio = inf(nG, 1); gov = repmat({''}, nG, 1);
        if ~FE.ok, P = -inf; return, end
        [rEl, bEl, cEl] = elementRatios(FE, st, LCall, nLC);
        fGov = false(size(rEl));
        if ~isempty(fat), fEl = fatigueRatios(FE); fGov = fEl > rEl; rEl = max(rEl, fEl); end
        for g2 = 1:nG
            e = find(ismember(FM.elMember, find(gid == g2)) & FE.alive);
            if isempty(e), ratio(g2) = 0; bratio(g2) = 0; continue, end
            [ratio(g2), i1] = max(rEl(e)); bratio(g2) = max(bEl(e));
            if fGov(e(i1)), gov{g2} = 'Fatigue (lap spectrum)'; else, gov{g2} = LC(cEl(e(i1))).name; end
        end
        P = -cm * FE.mass_kg + cK * Kscale * FE.K_NmPerDeg;
    end

    function Rr = report(sel, cat, FE, ratio, bratio, gov)
        if isempty(sel)   % baseline
            [rEl, bEl, cEl] = elementRatios(FE, st, LCall, nLC); sku = cell(nM, 1); od = zeros(nM, 1); wall = od;
            for k2 = 1:nM, s = secB(k2, :); od(k2) = s(1); wall(k2) = s(2); sku{k2} = sprintf('%gx%g', s(1), s(2)); end
            ratioM = zeros(nM, 1); bratioM = ratioM; govM = repmat({''}, nM, 1);
            for k2 = 1:nM
                e = find(FM.elMember == k2 & FE.alive); if isempty(e), continue, end
                [ratioM(k2), i1] = max(rEl(e)); bratioM(k2) = max(bEl(e)); govM{k2} = LC(cEl(e(i1))).name;
            end
            removed = M.optional;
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
        keepM = ~(M.optional & removed);                       % unused brace candidates are not part of the frame
        newIdx = zeros(nM, 1); newIdx(keepM) = 1:nnz(keepM);
        keepE = keepM(FM.elMember);
        Rr.X = FM.X; Rr.E = FM.E(keepE, :); Rr.elMember = newIdx(FM.elMember(keepE)); Rr.lab = M.name(FM.elMember(keepE));
        rc = M.ruleClass;
        if ~isempty(sel)
            for k2 = 1:nM
                g2 = gid(k2);
                if ~gMand(g2) && strcmp(gRole{g2}, 'structural') && sel(g2) > 0 && ~cat.classC(sel(g2)), rc{k2} = 'NS'; end
            end
        end
        T = table(M.name, M.role, M.application, rc, sku, od, wall, M.length_mm, FE.memberMass_kg, ratioM, bratioM, govM, es, removed, M.mandatory, M.optional, ...
            'VariableNames', {'member', 'role', 'application', 'ruleClass', 'sku', 'od_mm', 'wall_mm', 'length_mm', 'mass_kg', 'stressRatio', 'bucklingRatio', 'governingCase', 'energyShare', 'removed', 'mandatory', 'brace'});
        Rr.members = T(keepM, :);
        real = keepM & ~strcmp(sku, 'engine') & ~removed;
        [u, ~, iu] = unique(sku(real));
        cnt = accumarray(iu, 1); len = accumarray(iu, M.length_mm(real)) / 1000;
        odu = accumarray(iu, od(real), [], @max); wu = accumarray(iu, wall(real), [], @max);
        Rr.skus = table(u, odu, wu, cnt, len, ceil(len * 1.1 / 6), 'VariableNames', {'sku', 'od_mm', 'wall_mm', 'count', 'totalLength_m', 'stock6m'});
        [rE, bE, cE] = elementRatios(FE, st, LCall, nLC); fE = zeros(size(rE)); if ~isempty(fat) && ~isempty(sel), fE = fatigueRatios(FE); end
        Rr.elementRatios = table(rE, bE, fE, {LC(cE).name}', 'VariableNames', {'static', 'buckling', 'fatigue', 'staticCase'});
        Rr.mass_kg = FE.mass_kg; Rr.K_NmPerDeg = FE.K_NmPerDeg; Rr.FE = rmfield(FE, 'elForce'); Rr.keepElements = find(keepE);
    end
end

% =====================================================================================================================
function b = better(k1, P1, k0, P0)
% fewer members that no tube can save first, then points
n1 = nnz(k1); n0 = nnz(k0);
b = n1 < n0 || (n1 == n0 && P1 > P0);
end

function [rEl, bEl, cEl] = elementRatios(FE, st, LC, nLC)
% per element: worst combined stress / allowable and column (buckling + bending interaction) ratio over the STATIC cases
% 1..nLC (the fatigue basis's unit cases follow them and are skipped), allowable per case kind
nC = size(FE.tension, 2); if nargin < 4 || isempty(nLC), nLC = nC; end
cs = 1:min(nLC, nC); nE = numel(FE.A);
sAll = repmat(st.SyWeld / st.SFstress, 1, numel(cs));
if nargin > 2 && isfield(LC, 'kind'), sAll(strcmp({LC(cs).kind}, 'design')) = st.SyWeld / st.SFdesign; end
Z = FE.I ./ (FE.D / 2);
Nt = FE.tension(:, cs); Mb = FE.bending(:, cs);
sig = abs(Nt) ./ FE.A + Mb ./ Z; tau = FE.torque(:, cs) ./ (2 * Z);
vm = sqrt(sig.^2 + 3 * tau.^2) ./ sAll;
% column strength (4 Nov 2026 review): Euler above the transition slenderness Cc = pi sqrt(2 E / Sy), Johnson's parabola
% below it (the SIS diagonal at KL/r 77: Euler 334 MPa, Johnson 156), on the length between brace points (frameFE Lb);
% axial + bending interaction, AISC 360 H1-1: P/Pc + 8/9 M/Mc (P/Pc >= 0.2), else P/(2 Pc) + M/Mc
Lb = FE.L; if isfield(FE, 'Lb'), Lb = FE.Lb; end
sl = st.Kbuckling * Lb(:) ./ sqrt(FE.I(:) ./ FE.A(:)); Cc = pi * sqrt(2 * st.E / st.SyWeld);
scr = pi^2 * st.E ./ sl.^2; jj = sl < Cc; scr(jj) = st.SyWeld - (st.SyWeld^2 / (4 * pi^2 * st.E)) * sl(jj).^2;
Pc = scr .* FE.A(:) / st.SFbuckling;
Pq = max(-Nt, 0); pr = Pq ./ Pc; mr = (Mb ./ Z) ./ sAll;
bk = pr / 2 + mr; hi = pr >= 0.2; bk(hi) = pr(hi) + 8 / 9 * mr(hi); bk(Pq <= 0) = 0;
vm(~FE.alive | FE.isEngine, :) = 0; bk(~FE.alive | FE.isEngine, :) = 0;
[rEl, cEl] = max(vm, [], 2); bEl = max(bk, [], 2);
if isempty(cs), rEl = zeros(nE, 1); bEl = rEl; cEl = ones(nE, 1); end
end

function n = neqOf(x, m)
% equivalent cycles of a history's largest range: sum n_i (ds_i / ds_max)^m over its rainflow cycles (ASTM E1049)
x = x(:);
if max(x) - min(x) <= 1e-9 * max(1, max(abs(x))), n = 0; return, end
c = rainflow(x); r = c(:, 2); n = sum(c(:, 1) .* (r / max(r)) .^ m);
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

function T = mountFlags(FM, LC, best)
% every load point: its host member, tab arm (hardpoint to tube centreline), distance to the nearest junction (after the
% braces chosen) and the peak force - the list of brackets / node moves the CAD must close
[jn, host] = junctions(FM, best);
fn = fieldnames(FM.loadNode); rows = cell(0, 6);
for k = 1:numel(fn)
    n = FM.loadNode.(fn{k}); arm = norm(FM.loadPoint.(fn{k}) - FM.X(n, :));
    F = 0; for c = 1:numel(LC), F = max(F, norm(LC(c).F(n, 1:3))); end
    d = 0;
    if ~jn(n) && host(n) > 0
        on = unique(FM.E(FM.elMember == host(n), :)); cand = on(jn(on));
        if isempty(cand), d = inf; else, d = min(vecnorm(FM.X(cand, :) - FM.X(n, :), 2, 2)); end
    end
    nm = ''; if host(n) > 0, nm = FM.members.name{host(n)}; end
    rows(end + 1, :) = {fn{k}, nm, arm, d, F, arm > 60 || d > 60}; %#ok<AGROW>
end
T = cell2table(rows, 'VariableNames', {'loadPoint', 'member', 'tabArm_mm', 'toJunction_mm', 'Fmax_N', 'needsBracket'});
end

function [jn, host] = junctions(FM, best)
% junction = a node where two or more live members meet (the engine tie excluded); host = the member through a node
X = FM.X; nN = size(X, 1); E = FM.E; em = FM.elMember;
live = true(size(E, 1), 1);
if nargin > 1 && ~isempty(best)
    [~, ~, gid] = unique(FM.members.pair, 'stable'); s = best.sel(gid); live = s(em) ~= -1;
end
eng = strcmp(FM.members.role(em), 'engine'); live = live & ~eng;
mem = accumarray([E(live, 1); E(live, 2)], [em(live); em(live)], [nN 1], @(v) {unique(v)});
jn = cellfun(@numel, mem) >= 2; host = zeros(nN, 1);
for i = 1:nN, if ~isempty(mem{i}), host(i) = mem{i}(1); end, end
end

function [FM, T] = addBraceCandidates(FM, LC, bo)
% Ground structure of mount braces: for every load point whose tab foot is more than one tube diameter from a frame
% junction, up to bo.perLoad (3) braces from the foot to a junction of ANOTHER member, 80..450 mm long, >= 30 deg to the
% host tube, ranked by how well they line up with the loads at that point (axial = no bending) and by length. A brace must
% stay in a frame plane - side panel, floor, front-bay roof, or the rear box behind the engine - and clear the engine
% envelope, the diff / sprocket, the chain run and the half shafts (fabrication + packaging sanity, CAD confirms).
% Left / right braces are mirror pairs (one design variable).
V = FM.V; X = FM.X; E = FM.E; em = FM.elMember;
nPer = getfield_or(bo, 'perLoad', 3); Lmin = getfield_or(bo, 'minLength', 80); Lmax = getfield_or(bo, 'maxLength', 450);
dMin = getfield_or(bo, 'nodeDistance', 25.4); angMin = getfield_or(bo, 'minAngle', 30);   % AWS D1.1 tubular joints: dihedral >= 30 deg
r = getfield_or(V, 'TUBE_OD', 25.4) / 2;
[jn, host] = junctions(FM);
g = @(n, d) getfield_or(V, n, d);
xs = [g('BH_X', -400), g('FH_X', 170), g('MH_X', 1160), g('POST_X', 1700)]; ys = [g('BH_Y', 200), g('FH_Y', 220), g('MH_Y', 300), g('POST_Y', 255)];
ySide = @(x) interp1(xs, ys, min(max(x, xs(1)), xs(end)));
zRoof = @(x) g('BH_Z1', 450) + (g('FUP_Z', 412) - g('BH_Z1', 450)) * (x - xs(1)) / (xs(2) - xs(1));
eb = [g('ENGBOX_X0', 1070), g('ENGBOX_X1', 1557); -g('ENGBOX_Y', 230), g('ENGBOX_Y', 230); g('ENGBOX_Z0', 81), g('ENGBOX_Z1', 640)] + [-1 1] * (r + 15);
dx = g('DIFF_X', 1625); dy = g('DIFF_Y', 25); dz = g('DIFF_Z', 256); dh = g('DIFF_HALF', 150); ro = 136;
db = [dx - ro, dx + ro; dy - dh, dy + dh; dz - ro, dz + ro] + [-1 1] * (r + 15);
sh = {[dx dh dz; g('RWC_X', 1550) g('RWC_Y', 605) g('RWC_Z', 256)], [dx -dh dz; g('RWC_X', 1550) -g('RWC_Y', 605) g('RWC_Z', 256)]};
ch = [g('SPR_X', 1455) g('SPR_Y', -116) g('SPR_Z', 360); dx g('SPR_Y', -116) dz];
inBox = @(p, B) all(p >= B(:, 1)' & p <= B(:, 2)', 2);
zFloor = @(x) g('BH_Z0', 183) + (g('FH_BASE_Z', 83) - g('BH_Z0', 183)) * (x - xs(1)) / (xs(2) - xs(1));
% keep-outs for braces: the pedal box envelope and the T.1.2 / FS T 4.2 leg template (350 x 350 swept from 100 mm behind the
% pedal face / toe to the steering-wheel bottom, from the floor; +-25 mm centre band exempt) - CAD confirms with the rules
kos = {};
if isfield(V, 'PEDAL_X0'), kos{end + 1} = [V.PEDAL_X0 V.PEDAL_X1; -V.PEDAL_Y V.PEDAL_Y; V.PEDAL_Z0 V.PEDAL_Z1] + [-1 1] * (r + 15); end
if isfield(V, 'DRV_TOE_X') && isfield(V, 'SW_BOT_X')
    kos{end + 1} = [V.DRV_TOE_X + 100, V.SW_BOT_X; -175, 175; g('SIS_LO_Z', 83), g('SIS_LO_Z', 83) + 350] + [-1 1] * (r + 15);
end
ls = getfield_or(bo, 'linkSegs', zeros(0, 7));
% pickup-first options (4 Nov 2026, MR005-F; handoff 5.3): engine bosses get braces (two tubes per boss holds the
% block axially; four single tubes are a mechanism held in bending), braces may land on other load-point feet, and the
% first footExempt mm from a foot are the bracket's own (exempt from keep-outs and the frame-plane rule)
footEx = getfield_or(bo, 'footExempt', 0); incEng = getfield_or(bo, 'includeEngine', false); toLoad = getfield_or(bo, 'toLoadNodes', false);
    function okP = placeable(pa, pb, freePlane)
        % (nested: its variable names are kept distinct from the parent's loop variables)
        tS = (0.05:0.05:0.95)'; PP = pa + tS .* (pb - pa); okP = true;   % ~5 % steps, ends included (4 Nov 2026 review)
        for iq = 1:numel(tS)
            pt = PP(iq, :);
            if nargin < 3, freePlane = false; end
            if norm(pt - pa) <= footEx, continue, end
            plane = freePlane || abs(pt(2)) >= ySide(pt(1)) - 70 || pt(3) <= g('SIS_LO_Z', 83) + 40 || (pt(1) <= xs(2) && (pt(3) >= zRoof(pt(1)) - 40 || pt(3) <= zFloor(pt(1)) + 40)) || pt(1) >= eb(1, 2) + 15;
            % an engine boss's own tubes start ON the crankcase, so the engine's oversized bounding box cannot apply to
            % them (freePlane marks them); the diff, shafts, chain and actuation keep-outs still do - CAD checks crankcase clearance
            if ~plane || (inBox(pt, eb) && ~freePlane) || inBox(pt, db), okP = false; return, end
            for ik = 1:numel(kos), if inBox(pt, kos{ik}) && abs(pt(2)) > 25, okP = false; return, end, end   % |Y| <= 25: template exempt band
            for ih = 1:2, if segD(pt, sh{ih}(1, :), sh{ih}(2, :)) < 50 + r, okP = false; return, end, end
            if segD(pt, ch(1, :), ch(2, :)) < ro + r + 5, okP = false; return, end
            % the pushrods, rockers and dampers (4 Nov 2026): a brace may not pass through the actuation - team 15 mm clearance
            % to the link / damper surface; the first 45 mm from the foot are the bracket's own (an actuation tab foot)
            if norm(pt - pa) > 45
                for il = 1:size(ls, 1), if segD(pt, ls(il, 1:3), ls(il, 4:6)) < ls(il, 7) + r + 15, okP = false; return, end, end
            end
        end
    end
fn = fieldnames(FM.loadNode); rows = cell(0, 8); added = zeros(0, 2);
forcedP = getfield_or(bo, 'forced', {});   % load-point name prefixes that get forced pickup-node mounts
pkNames = fn(~cellfun(@isempty, regexp(fn, '^(FLFAI|FUFAI|FLRAI|FURAI|RLFAI|RUFAI|RLRAI|RURAI|RTLI|TRI)_[LR]$', 'once')));
pkN = cellfun(@(c) FM.loadNode.(c), pkNames);
Mt = FM.members;
for k = 1:numel(fn)
    nmL = fn{k};
    isEngL = startsWith(nmL, 'ENG_'); if endsWith(nmL, '_R') || strcmp(nmL, 'ENG_CG') || (isEngL && ~incEng), continue, end
    nmR = ''; if endsWith(nmL, '_L'), nmR = [nmL(1:end - 2) '_R']; end
    n = FM.loadNode.(nmL); if host(n) == 0, continue, end
    hm = host(n); atN = unique(em(any(E == n, 2) & ~strcmp(Mt.role(em), 'engine')));
    hostStr = strjoin(unique(Mt.pair(atN), 'stable'), '|');
    % off-node load points (> one tube diameter from a junction) AND load points at junctions: a pickup at a node can
    % still bend its tubes when the node is not triangulated in the load's direction (MR003 FLRAI at the Front Hoop
    % lower-pickup node: no fore-aft member there, the hoop leg took the braking load in bending)
    if ~jn(n)
        on = unique(E(em == hm, :)); oj = on(jn(on));
        if ~isempty(oj) && min(vecnorm(X(oj, :) - X(n, :), 2, 2)) <= dMin, continue, end
    end
    Fn = zeros(numel(LC), 3); for c = 1:numel(LC), Fn(c, :) = LC(c).F(n, 1:3); end
    Fm = max(vecnorm(Fn, 2, 2));
    % engine bosses carry no nodal load of their own (the engine mass sits on its CG node and reaches the bosses through the
    % rigid block), so their braces are scored on geometry alone: any axis counts, shorter is better (MR005-F)
    if Fm <= 0 && isEngL, Fn = eye(3); Fm = 1; end
    if Fm <= 0, continue, end
    % FORCED pickup-node mounts (4 Nov 2026, MR005-F, team convention): engine bosses, rocker pivots and damper eyes get
    % their OWN two tubes landing on suspension-pickup nodes (station junctions as fallback), the pair preferring two nodes
    % that share a frame member so the mount closes its own triangle. They are always built (not optional), and the old
    % single host (engine run, rocker / damper lateral) becomes removable through opts.topologyLoaded.
    isF = ~isempty(forcedP) && any(cellfun(@(pp) startsWith(nmL, pp), forcedP));
    if isF
        cF = unique([find(jn); pkN(:)]); cF = cF(cF ~= n);
        if ~isEngL, cF = cF(sign(X(cF, 2)) == sign(X(n, 2)) | abs(X(cF, 2)) < 30); end
        scF = -inf(numel(cF), 1);
        for q = 1:numel(cF)
            j = cF(q); v = X(j, :) - X(n, :); L = norm(v); if L < Lmin || L > Lmax, continue, end
            u = v / L; if tubeAngle(X, E, em, Mt.role, j, -u) < angMin, continue, end
            if ~isEngL && tubeAngle(X, E, em, Mt.role, n, u) < angMin, continue, end
            if any(all(sort(E, 2) == sort([n j]), 2)), continue, end
            if ~placeable(X(n, :), X(j, :), isEngL), continue, end
            scF(q) = max(abs(Fn * u')) / Fm - 0.5 * L / Lmax + 1.0 * ismember(j, pkN);
        end
        [ssF, oF] = sort(scF, 'descend'); oF = oF(isfinite(ssF)); oF = oF(1:min(8, numel(oF)));
        best2 = []; bsc = -inf;
        for a1 = 1:numel(oF)
            for a2 = a1 + 1:numel(oF)
                j1 = cF(oF(a1)); j2 = cF(oF(a2));
                u1 = (X(j1, :) - X(n, :)) / norm(X(j1, :) - X(n, :)); u2 = (X(j2, :) - X(n, :)) / norm(X(j2, :) - X(n, :));
                if acosd(min(max(u1 * u2', -1), 1)) < angMin, continue, end
                shared = any(ismember(unique(em(any(E == j1, 2))), unique(em(any(E == j2, 2)))));
                s12 = scF(oF(a1)) + scF(oF(a2)) + 0.5 * shared;
                if s12 > bsc, bsc = s12; best2 = [j1 j2]; end
            end
        end
        if isempty(best2) && ~isempty(oF), best2 = cF(oF(1)); end
        for q = 1:numel(best2)
            j = best2(q); base = sprintf('mount %s %d', regexprep(nmL, '_L$', ''), q);
            pairsF = {n, j, base, 'C'};
            if ~isempty(nmR)
                nR = FM.loadNode.(nmR); [dj, jR] = min(vecnorm(X - X(j, :) .* [1 -1 1], 2, 2));
                if dj <= 2 && placeable(X(nR, :), X(jR, :), false)
                    pairsF = {n, j, [base '_L'], 'L'; nR, jR, [base '_R'], 'R'};
                else
                    pairsF = {n, j, [base '_L'], 'L'};
                end
            end
            for p = 1:size(pairsF, 1)
                E(end + 1, :) = [pairsF{p, 1} pairsF{p, 2}]; %#ok<AGROW>
                Mt = [Mt; {pairsF{p, 3}, 'mount', 'pickup-node mount (team convention; F.3.3 / FS T 3.2.5 non-structural allowed)', 'NS', base, pairsF{p, 4}, ...
                    norm(X(pairsF{p, 2}, :) - X(pairsF{p, 1}, :)), false, false, false, ''}]; %#ok<AGROW>
                em(end + 1, 1) = height(Mt); added(end + 1, :) = [pairsF{p, 1} pairsF{p, 2}]; %#ok<AGROW>
            end
            rows(end + 1, :) = {base, nmL, 'forced', targetName(FM, j), norm(X(j, :) - X(n, :)), scF(cF == j), X(n, :), X(j, :)}; %#ok<AGROW>
        end
        continue
    end
    cand = find(jn);
    if toLoad, lnAll = struct2cell(FM.loadNode); lnAll = cellfun(@(c) c(:), lnAll, 'UniformOutput', false); cand = unique([cand; vertcat(lnAll{:})]); end
    cand = cand(~ismember(cand, n) & (sign(X(cand, 2)) == sign(X(n, 2)) | abs(X(cand, 2)) < 30));
    cand = cand(arrayfun(@(jj) ~any(ismember(unique(em(any(E == jj, 2))), atN)) || jn(n), cand));   % another member (or any, from a node)
    sc = -inf(numel(cand), 1);
    for q = 1:numel(cand)
        j = cand(q); v = X(j, :) - X(n, :); L = norm(v); if L < Lmin || L > Lmax, continue, end
        u = v / L; if tubeAngle(X, E, em, Mt.role, n, u) < angMin || tubeAngle(X, E, em, Mt.role, j, -u) < angMin, continue, end
        if any(all(sort(E, 2) == sort([n j]), 2)), continue, end
        if ~placeable(X(n, :), X(j, :), isEngL), continue, end
        sc(q) = max(abs(Fn * u')) / Fm - 0.5 * L / Lmax;
    end
    % a lateral between the left and right load points (carries the pickups' Y loads axially)
    if ~isempty(nmR)
        nR0 = FM.loadNode.(nmR); vL = X(nR0, :) - X(n, :); LL = norm(vL);
        if LL > Lmin && LL < 700 && ~any(all(sort(E, 2) == sort([n nR0]), 2)) && placeable(X(n, :), X(nR0, :)) && ...
                tubeAngle(X, E, em, Mt.role, n, vL / LL) >= angMin && tubeAngle(X, E, em, Mt.role, nR0, -vL / LL) >= angMin
            base = sprintf('lateral %s', regexprep(nmL, '_L$', ''));
            E(end + 1, :) = [n nR0]; %#ok<AGROW>
            Mt = [Mt; {base, 'mount', 'pickup lateral (F.3.3 non-structural allowed)', 'NS', base, 'C', LL, false, true, true, hostStr}]; %#ok<AGROW>
            em(end + 1, 1) = height(Mt); added(end + 1, :) = [n nR0]; %#ok<AGROW>
            rows(end + 1, :) = {base, nmL, hostStr, nmR, LL, max(abs(Fn * (vL / LL)')) / Fm, X(n, :), X(nR0, :)}; %#ok<AGROW>
        end
    end
    [ss, o] = sort(sc, 'descend'); o = o(isfinite(ss)); o = o(1:min(nPer, numel(o)));
    for q = 1:numel(o)
        j = cand(o(q)); base = sprintf('brace %s %d', regexprep(nmL, '_L$', ''), q);
        if any(all(sort(added, 2) == sort([n j]), 2)), continue, end
        if isempty(nmR)
            pairs = {n, j, base, 'C'};
        else
            nR = FM.loadNode.(nmR); [dj, jR] = min(vecnorm(X - X(j, :) .* [1 -1 1], 2, 2));
            if dj > 2 || ~jn(jR) || ~placeable(X(nR, :), X(jR, :)), continue, end   % the mirror must clear the asymmetric keep-outs (chain side)
            pairs = {n, j, [base '_L'], 'L'; nR, jR, [base '_R'], 'R'};
        end
        for p = 1:size(pairs, 1)
            E(end + 1, :) = [pairs{p, 1} pairs{p, 2}]; %#ok<AGROW>
            Mt = [Mt; {pairs{p, 3}, 'mount', 'mount brace (F.3.3 non-structural allowed)', 'NS', base, pairs{p, 4}, ...
                norm(X(pairs{p, 2}, :) - X(pairs{p, 1}, :)), false, true, true, hostStr}]; %#ok<AGROW>
            em(end + 1, 1) = height(Mt); added(end + 1, :) = [pairs{p, 1} pairs{p, 2}]; %#ok<AGROW>
        end
        rows(end + 1, :) = {base, nmL, hostStr, targetName(FM, j), norm(X(j, :) - X(n, :)), ss(q), X(n, :), X(j, :)}; %#ok<AGROW>
    end
end
FM.E = E; FM.elMember = em; FM.members = Mt;
T = cell2table(rows, 'VariableNames', {'pair', 'loadPoint', 'host', 'toMember', 'length_mm', 'score', 'from', 'to'});
end

function S = actuationLinkSegs(car)
% pushrod, rocker arms and damper of both axles, both sides, at ride: [a(1x3) b(1x3) radius] rows (brace keep-outs)
S = zeros(0, 7);
try
    lr = car.structure.compliance.linkTube_mm(1) / 2; dr = car.setup.damper.envelope.bodyR_mm;
    for ax = {'hpFront', 'hpRear'}
        h = car.geometry.(ax{1}); if ~isfield(h, 'bellcrank'), continue, end
        P0 = h.pushrod.inboardOnArm; RP = h.bellcrank.pushrodArmPoint0; RD = h.bellcrank.damperArmPoint0; PV = h.bellcrank.pivot;
        DC = h.damper.chassisPoint;
        for sg = [1 -1]
            m = [1 sg 1];
            S = [S; P0 .* m, RP .* m, lr; PV .* m, RP .* m, lr; PV .* m, RD .* m, lr; RD .* m, DC .* m, dr]; %#ok<AGROW>
        end
    end
catch
    S = zeros(0, 7);
end
end

function a = tubeAngle(X, E, em, role, n, u)
% smallest angle (deg) between direction u leaving node n and every tube at n (weldability: a brace needs room to fish-mouth)
e = find(any(E == n, 2) & ~strcmp(role(em), 'engine')); a = 90;
for k = e'
    o = E(k, E(k, :) ~= n); if isempty(o), continue, end
    w = X(o(1), :) - X(n, :); w = w / norm(w); a = min(a, acosd(min(max(u * w', -1), 1)));
end
end

function s = targetName(FM, j)
e = any(FM.E == j, 2); m = unique(FM.elMember(e)); s = strjoin(FM.members.name(m(1:min(2, end))), ' / ');
end

function d = segD(p, a, b)
ab = b - a; t = min(max(((p - a) * ab') / (ab * ab'), 0), 1); d = norm(p - (a + t * ab));
end
