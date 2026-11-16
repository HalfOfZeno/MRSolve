function [T, source] = rankedTargets(car, rankingFile)
%RANKEDTARGETS Ordered optimisation stages of the ranked (lexicographic)
% corner optimizer for each axle - the port of the rebuilt
% FSAE_Suspension_Sim's config/designTargets.m (29 Sep 2026) onto the
% suite's one car struct and its own ranking study (opt/rankingStudy.m).
%
%   T = rankedTargets(car)                 reads reports/ranking/ranking.mat
%                                          when it exists (rankingStudy output)
%   T = rankedTargets(car, rankingFile)    a specific ranking .mat ('' = none)
%   [T, source] = ...                      source = the file used, or 'default'
%
% Corner stages start with the geometry quantities the lap sim can value,
% ordered by the points they are worth in the ranking study:
%   rollCamber   lower is better across the whole range (floor 0); the
%                design.maxHeaveCamber_deg hard limit caps what it can cost
%                in heave, braking and aero (now also modelled by
%                tires/camber_to_ground.m)
%   rcHeight     band = the heights the lap sim values within 0.25 points
%                of its best (with LLTD re-tuned that is usually the whole
%                swept range); without a ranking: kinematicTargets' band
% followed by what the lap sim cannot see, in order of effect on the tyres
% and the driver: bumpSteer, rcMigration, anti (dive / squat), then the
% steering quantities (kpi, scrub, caster, trail, ackermann - bands from
% opt/kinematicTargets.m so the dashboards and the optimizer agree).
% Each stage: metric, type ('value' | 'band' | 'floor'), target, and the
% tolerance it is held within while later stages are optimised.
% Actuation stages set the motion ratio at which the LIGHTEST catalogue
% spring gives the target ride frequency (keeping V.3.1.1 travel inside the
% damper stroke) with a slightly rising rate (progression 1.05).
rp = rankedParams(car);
if nargin < 2
    rankingFile = fullfile(suiteRoot(), 'reports', 'ranking', 'ranking.mat');
end
S = [];
source = 'default';
if ~isempty(rankingFile) && isfile(rankingFile)
    S = load(rankingFile);
    if isfield(S, 'ranking'), source = rankingFile; else, S = []; end
end
stage = @(metric, type, target, tol) struct('metric', metric, 'type', type, 'target', target, 'tol', tol);
for axle = {'front', 'rear'}
    a = axle{1};
    K = kinematicTargets(a, carToVp(car));
    steering = [stage('kpi', 'band', K.kpi_deg, 0.25); stage('scrub', 'band', K.scrub_mm, 1)];
    if strcmp(a, 'front')
        steering = [steering; stage('caster', 'band', K.caster_deg, 0.25); stage('trail', 'band', K.trail_mm, 1); ...
                    stage('ackermann', 'band', K.ackermannPct_fullLock, 5)];
    end
    rcBand = K.rcHeight_mm;
    camberPts = 1; rcPts = 0;                      % default order: roll camber first
    camberTol = 0.01;
    if ~isempty(S)
        row = @(field) S.ranking(strcmp(S.ranking.LTSField, field), :);
        camber = row(['roll_camber_coeff_' a]);
        rc = row(['roll_center_height_' a '_m']);
        if ~isempty(camber) && ~isempty(rc)
            camberPts = camber.PointsAtStake; rcPts = rc.PointsAtStake;
            sweep = rc.Sweep{1};
            near = sweep.Value(sweep.Points >= max(sweep.Points) - 0.25);
            rcBand = 1000 * [min(near), max(near)];
            % 16 Nov 2026 (ranking v2c on fsScoreCar): the near-best band can sit at the END of the swept range (front
            % 100 mm, rear 10 mm) where the scorer shows a step (rear: +4.8 pts from 37.5 to 10 mm after a flat 0.3 pts
            % over 37.5-120) that looks like a bar-bound / trim-regime artefact, and the QSS has no jacking - so the band
            % is clamped into the engineering band of opt/kinematicTargets (front 25-50, rear 50-75 mm; Milliken RCVD
            % ch. 17, Smith Tune to Win ch. 2). The ranking still ORDERS the stages (points at stake).
            Kb = K.rcHeight_mm; rcBand = min(max(rcBand, Kb(1)), Kb(2));
            % the roll-camber hold is worth the same quarter point as the
            % roll-centre band (16 Oct 2026): tolerance = 0.25 points at the
            % sweep's mean exchange rate, never tighter than 0.01
            cs = camber.Sweep{1};
            slope = abs((cs.Points(end) - cs.Points(1)) / (cs.Value(end) - cs.Value(1)));
            if isfinite(slope) && slope > 0, camberTol = max(0.01, 0.25 / slope); end
        end
    end
    % .hold marks the stages with a price in points: the joint polish after
    % the lexicographic pass keeps them within their achieved error + tol and
    % lets every other target trade at its tolerance's exchange rate
    geometry = {setfield(stage('rollCamber', 'floor', 0, camberTol), 'hold', true), camberPts; setfield(stage('rcHeight', 'band', rcBand, 2), 'hold', true), rcPts};
    [~, order] = sort([geometry{:, 2}], 'descend');
    % rcMigration tolerance 2 -> 10 mm (25 Oct 2026, gap 7 polish): the metric
    % is the RMS roll-centre height migration over +-25 mm of travel. Every
    % run since 14 Oct missed 2 mm by 16-23 mm and the polish could never
    % recover it - the short swing arms an FSAE pickup box allows move the
    % RC ~15 mm over that travel by construction (Smith ch. 2; Milliken 17).
    % 10 mm is a reachable target that still keeps the jacking / roll-moment
    % arm from wandering; the stage stays unpriced and below bump steer.
    rcMigTol = getfield_or(getfield_or(car, 'design', struct()), 'rcMigrationTol_mm', 10);
    % bump-steer tolerance (4 Nov 2026, MR004): car.design.bumpSteerTolFront / bumpSteerTolRear (deg RMS over +-25 mm,
    % default 0.02) - with the rack forced high a 0.02 hold left the front roll centre 46 mm above its band; ~0.1 deg RMS
    % is still a well-sorted FSAE front
    bsTol = getfield_or(car.design, ['bumpSteerTol' upper(a(1)) a(2:end)], 0.02);
    rest = {stage('bumpSteer', 'value', 0, bsTol); stage('rcMigration', 'value', 0, rcMigTol); stage('anti', 'band', K.anti_pct, 1)};
    rest = [rest; num2cell(steering)];
    for q = 1:numel(rest), rest{q}.hold = false; end
    T.(a).corner = [geometry(order, 1); rest];
    % DECISION 24 Oct 2026 - rear bump steer ranks ABOVE the priced geometry
    % stages (car.design.rearBumpSteerFirst, default true). The ranking study
    % prices roll camber at ~19 points because the QSS lap sim sees camber but
    % is a point-mass that cannot see toe, so rear bump steer has NO price in
    % the ranking even though it is the roll-steer term that sets stability
    % (v6's +0.05 deg/mm rear toe gave K = -2 deg/g on the transient model;
    % Smith, Tune to Win ch. 3: rear toe change is the stability item; Milliken
    % ch. 17 roll steer). Holding roll camber at its tolerance (0.01 deg/deg)
    % capped the rear toe link at ~6 deg of bump steer (23 Oct diagnostic), so
    % at the rear the toe link is designed first and roll camber is minimised
    % in the room that leaves. The front keeps the points order (steering
    % geometry is designed with the tie rod anyway).
    if strcmp(a, 'rear') && getfield_or(car.design, 'rearBumpSteerFirst', true)
        ib = find(strcmp(cellfun(@(c) c.metric, T.(a).corner, 'UniformOutput', false), 'bumpSteer'), 1);
        T.(a).corner = [T.(a).corner(ib); T.(a).corner([1:ib-1, ib+1:end])];
    end
    % DECISION 4 Nov 2026 (MR004) - front bump steer first when the package forces the rack high
    % (car.design.frontBumpSteerFirst, default false). MR003 v3 put the rack above the pedal box (Z >= 411)
    % and the points order held roll camber first: bump steer ended 0.51 deg RMS (car seed) / 0.73 (generic,
    % after the polish traded it) over +-25 mm, v2c had 0.03. Zero bump steer needs the inner tie-rod point on
    % the front-view line of the inner pivots (Milliken ch. 17; Smith, Tune to Win ch. 3), so with the rack
    % high the wishbone inner pivots must follow it - which costs roll camber. Toe is invisible to the QSS lap
    % sim, so the order cannot price it; bump steer is set first and roll camber is minimised in the room left.
    if strcmp(a, 'front') && getfield_or(car.design, 'frontBumpSteerFirst', false)
        ib = find(strcmp(cellfun(@(c) c.metric, T.(a).corner, 'UniformOutput', false), 'bumpSteer'), 1);
        T.(a).corner = [T.(a).corner(ib); T.(a).corner([1:ib-1, ib+1:end])];
    end
    % car.design.bandsFirst (cellstr of axles, default {}; 4 Nov 2026, MR005-F): the kinematic bands rank AHEAD of
    % roll camber and are held. Without a ranking file roll camber (floor 0) went first; minimising it shortens the
    % front-view swing arm and lifts the roll centre (MR005 design A front: RC 169 mm vs the 25-50 band). Order kept:
    % bump steer (if first), RC, trail, Ackermann, KPI, scrub, caster, anti, then roll camber, then RC migration.
    if any(strcmp(getfield_or(car.design, 'bandsFirst', {}), a))
        names = cellfun(@(c) c.metric, T.(a).corner, 'UniformOutput', false);
        pri = getfield_or(car.design, 'bandsOrder', {'bumpSteer', 'rcHeight', 'trail', 'ackermann', 'kpi', 'scrub', 'caster', 'anti', 'rollCamber', 'rcMigration'});
        % car.design.bandsOrder (5 Nov 2026, MR005-F): the default order put roll camber 9th and it ended 1.24-1.28 deg/deg
        % on both fronts (design A front 0.60) - 10 FS points lost on the QSS at ClA 5.45 (337.1 vs design A 347.2). The
        % ranking study prices roll camber at ~19 points and scrub / caster / Ackermann at none, so the MR005-F re-solve
        % puts roll camber straight after the RC band (and trail) and the unpriced steering bands after it.
        [~, ord] = ismember(pri, names); ord = ord(ord > 0); rst = setdiff(1:numel(names), ord, 'stable');
        T.(a).corner = T.(a).corner([ord rst]);
        for q = 1:numel(T.(a).corner)
            if any(strcmp(T.(a).corner{q}.metric, {'rcHeight', 'trail', 'ackermann', 'kpi', 'scrub', 'caster', 'anti'})), T.(a).corner{q}.hold = true; end
        end
    end
    % car.design.holdBumpSteer (default false): the joint polish keeps bump steer within its achieved error +
    % tolerance instead of trading it (MR003 v3 generic: 0.51 -> 0.73 deg RMS in the polish)
    if getfield_or(car.design, 'holdBumpSteer', false)
        ib = find(strcmp(cellfun(@(c) c.metric, T.(a).corner, 'UniformOutput', false), 'bumpSteer'), 1);
        T.(a).corner{ib}.hold = true;
    end
    T.(a).corner = [T.(a).corner{:}].';
    % the variables each metric physically depends on, in rankedCornerVariables'
    % layout (upper bj 1:3, mf 4:6, mr 7:9; lower bj 10:12, mf 13:15, mr 16:18;
    % tie outer 19:21, inner 22:24): lexOptimize tries a subspace SQP on them
    % first (16 Oct 2026)
    bj = [1:3, 10:12]; mounts = [4:9, 13:18]; tie = 19:24;
    hint = struct('bumpSteer', [tie, 13:18], 'ackermann', tie, 'kpi', bj, 'scrub', bj, 'caster', bj, 'trail', bj, 'anti', mounts, ...
        'rcHeight', [bj mounts], 'rcMigration', [bj mounts], 'rollCamber', [bj mounts]);
    for q = 1:numel(T.(a).corner), T.(a).corner(q).vars = hint.(T.(a).corner(q).metric); end
    spring = springSetupR(rp, a, 1);
    mr = min(0.99, sqrt(spring.wheelRate / (min(rp.springRatesLbIn) * 0.175127)));
    T.(a).actuation = [setfield(stage('motionRatio', 'value', mr, 0.01), 'hold', false); setfield(stage('progression', 'value', 1.05, 0.01), 'hold', false)];
    T.(a).pointsAtStake = struct('rollCamber', camberPts, 'rcHeight', rcPts);
end
T.source = source;
end

