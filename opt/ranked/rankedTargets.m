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
    rest = {stage('bumpSteer', 'value', 0, 0.02); stage('rcMigration', 'value', 0, 2); stage('anti', 'band', K.anti_pct, 1)};
    rest = [rest; num2cell(steering)];
    for q = 1:numel(rest), rest{q}.hold = false; end
    T.(a).corner = [geometry(order, 1); rest];
    T.(a).corner = [T.(a).corner{:}].';
    % the variables each metric physically depends on, in rankedCornerVariables'
    % layout (upper bj 1:3, mf 4:6, mr 7:9; lower bj 10:12, mf 13:15, mr 16:18;
    % tie outer 19:21, inner 22:24): lexOptimize tries a subspace SQP on them
    % first (16 Oct 2026)
    bj = [1:3, 10:12]; mounts = [4:9, 13:18]; tie = 19:24;
    hint = struct('bumpSteer', tie, 'ackermann', tie, 'kpi', bj, 'scrub', bj, 'caster', bj, 'trail', bj, 'anti', mounts, ...
        'rcHeight', [bj mounts], 'rcMigration', [bj mounts], 'rollCamber', [bj mounts]);
    for q = 1:numel(T.(a).corner), T.(a).corner(q).vars = hint.(T.(a).corner(q).metric); end
    spring = springSetupR(rp, a, 1);
    mr = min(0.99, sqrt(spring.wheelRate / (min(rp.springRatesLbIn) * 0.175127)));
    T.(a).actuation = [setfield(stage('motionRatio', 'value', mr, 0.01), 'hold', false); setfield(stage('progression', 'value', 1.05, 0.01), 'hold', false)];
    T.(a).pointsAtStake = struct('rollCamber', camberPts, 'rcHeight', rcPts);
end
T.source = source;
end

function r = suiteRoot()
r = fileparts(fileparts(fileparts(mfilename('fullpath'))));
end
