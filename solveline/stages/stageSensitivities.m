function out = stageSensitivities(spec, in, rc)
%STAGESENSITIVITIES Evaluate stage 'Sensitivities dP/dx' (15 Nov 2026): how many FS 2027 points each design lever is
% worth at the spec's car, by central differences of fsScoreCar - the exchange rates every trade study uses
% (kg vs downforce vs grip vs CG height), and the DIRECTION each lever should move.
%
%   def = stageSensitivities()               stage definition
%   out = stageSensitivities(spec, in, rc)   run it:  runSolveline('MR002G', 'evaluate', struct('stages', {{'sensitivities'}}))
%
% METHOD. dP/dx ~ (P(x + h) - P(x - h)) / 2h: second-order accurate, and symmetric so a curved response does not bias
% the slope (a forward difference would). The anti-roll bars are, by default, FROZEN at the car's own optimum (one full
% fsScoreCar first): the bar search picks between near-equal local optima, and its small jumps (~0.5 pts) would
% swamp a 2 kg mass step. bars = 'free' re-optimises them at every perturbed car - the 'team re-tunes' sensitivity,
% noisier but closer to what a change is worth after the setup is re-done; use larger steps with it.
% (Milliken RCVD ch. 1 / Smith, Engineer to Win ch. 18: an exchange rate is only useful with its setup assumption.)
%
% STAGE OPTIONS (all optional)
%   .ctx .fidelity        as stage score (default 'FS2027_ctx_v2c', 'qss')
%   .bars                 'frozen' (default) | 'free'
%   .variables            cellstr subset of the lever names below (default: all)
%   .steps                struct of name-safe overrides, e.g. struct('frameMass', 5)
% LEVERS (name, field id, default step h, unit)
%   frame mass            frameMass       2 kg     the 'Chassis frame' row
%   mass at the CG        massAtCG        2 kg     a ballast row at the CG (the pure-mass effect)
%   CG height             cgHeight        10 mm    every sprung row raised
%   sprung mass rearward  sprungX         20 mm    every sprung row moved +X (rearward: weight distribution)
%   unsprung mass         unsprung        0.5 kg   per corner, every unsprung row
%   torsional stiffness   torsion         150 N m/deg
%   downforce             cfdFactor       0.05     x the CFD ClA (aero.cfdFactor)
%   drag                  CdA             0.05     x CdA (aero.CD scaled)
%   aero balance          cop             0.02     front share of downforce (only seen with a context whose scoringCar
%                                                  aeroCop = 'car', FS2027_ctx_v2b; ledger L-S5-aeroCop)
%   final drive           finalDrive      0.2      ratio
%   tyre grip             muY             0.02     x the tyre's muY (tireFromPhysical refit)
%   driver skill          driverSkill     0.01     of the envelope
%
% OUTPUT out
%   .specId .specHash .ctx {name hash} .fidelity .bars ('frozen' | 'free') .barsAt (N m/deg, the frozen pair)
%   .baseline  .uncapped .capped .mass_kg .frontFraction .cgHeight_m
%   .rows      struct array: name id step unit dU dC (pts per unit, uncapped / capped) dEv (1 x 4 per event, uncapped)
%              Pm Pp (uncapped totals at x -/+ h) direction (text) error (text, '' when scored)
%   .table     the rows as a table
%   .notes     what the QSS cannot see (unsprung dynamics, yaw inertia), wheelbase / track (need the corners re-solved)
if nargin == 0
    out = definition(); return
end
t0 = tic;
rc.progress(0, sprintf('buildCar(''%s'')', spec.id));
car = buildCar(spec.id);
V = levers(car);
if ~isempty(in.variables)
    keep = ismember({V.id}, in.variables) | ismember({V.name}, in.variables);
    unknown = setdiff(in.variables, [{V.id}, {V.name}]);
    if ~isempty(unknown), error('MRSolve:sensitivities:variables', 'Unknown lever(s): %s.', strjoin(unknown, ', ')); end
    V = V(keep);
end
f = fieldnames(in.steps);
for k = 1:numel(f)
    j = strcmp({V.id}, f{k});
    if ~any(j), error('MRSolve:sensitivities:steps', 'steps.%s: no such lever id.', f{k}); end
    V(j).step = in.steps.(f{k});
end
rc.progress(0.02, 'baseline fsScoreCar (bar search)');
S0 = fsScoreCar(car, in.ctx, in.fidelity, struct());
fs = struct();
if strcmp(in.bars, 'frozen'), fs.barBox = [S0.bars(1), S0.bars(1) + 1e-3; S0.bars(2), S0.bars(2) + 1e-3]; end
if strcmp(in.bars, 'frozen')
    Sb = fsScoreCar(car, in.ctx, in.fidelity, fs);          % the baseline at the frozen box (= S0 to the bar tolerance)
else
    Sb = S0;
end
rows = struct('name', {}, 'id', {}, 'step', {}, 'unit', {}, 'dU', {}, 'dC', {}, 'dEv', {}, 'Pm', {}, 'Pp', {}, ...
    'direction', {}, 'error', {});
for k = 1:numel(V)
    rc.checkCancel();
    rc.progress(0.05 + 0.95 * (k - 1) / numel(V), sprintf('%s +/- %g %s', V(k).name, V(k).step, V(k).unit));
    h = V(k).step; r = struct('name', V(k).name, 'id', V(k).id, 'step', h, 'unit', V(k).unit, 'dU', NaN, 'dC', NaN, ...
        'dEv', NaN(1, 4), 'Pm', NaN, 'Pp', NaN, 'direction', '', 'error', '');
    try
        Sp = fsScoreCar(V(k).fn(car, h), in.ctx, in.fidelity, fs);
        Sm = fsScoreCar(V(k).fn(car, -h), in.ctx, in.fidelity, fs);
        r.dU = (Sp.pointsUncapped.total - Sm.pointsUncapped.total) / (2 * h);
        r.dC = (Sp.pointsCapped.total - Sm.pointsCapped.total) / (2 * h);
        r.dEv = (Sp.pointsUncapped.perEvent - Sm.pointsUncapped.perEvent) / (2 * h);
        r.Pm = Sm.pointsUncapped.total; r.Pp = Sp.pointsUncapped.total;
        r.direction = direction(r.dU, h, V(k));
    catch e
        r.error = e.message;
    end
    rows(end + 1) = r; %#ok<AGROW>
end
out = struct();
out.specId = spec.id; out.specHash = spec.hash;
out.ctx = struct('name', in.ctx.name, 'hash', in.ctx.hash); out.fidelity = in.fidelity; out.bars = in.bars;
out.barsAt = S0.bars;
out.baseline = struct('uncapped', Sb.pointsUncapped.total, 'capped', Sb.pointsCapped.total, ...
    'uncappedBarSearch', S0.pointsUncapped.total, 'mass_kg', car.mass.total_kg, ...
    'frontFraction', car.mass.frontFraction, 'cgHeight_m', car.mass.cgHeight_m);
out.rows = rows;
out.table = struct2table(rmfield(rows, {'dEv'}), 'AsArray', true);
out.notes = {'unsprung mass: the QSS has no road input, so only its mass is seen (a floor on the real cost)', ...
    'yaw inertia: not seen by the QSS (transient slalom prices it)', ...
    'wheelbase / track: need the corners re-solved (Step 7) - not perturbed here'};
if ~strcmp(getfield_or(in.ctx.scoringCar, 'aeroCop', 'staticWeight'), 'car')
    out.notes{end + 1} = sprintf(['context %s scores every car at CoP = its static front weight fraction: the aero-balance ' ...
        'row is 0 by construction and the weight-distribution row carries the aero balance with it'], in.ctx.name);
end
out.timing = struct('total_s', toc(t0));
rc.progress(1, sprintf('%d levers in %.0f s', numel(rows), toc(t0)));
end

% ------------------------------------------------------------------------------------------------- levers
function V = levers(car)
p0 = tirePhysicalParams(car.tires);
L = {
    'frame mass',            'frameMass',   2,    'kg',             @(c, s) compRow(c, 'Chassis frame', 'mass_kg', s)
    'mass at the CG',        'massAtCG',    2,    'kg',             @(c, s) massAtCG(c, s)
    'CG height',             'cgHeight',    10,   'mm',             @(c, s) shiftSprung(c, 'z_mm', s)
    'sprung mass rearward',  'sprungX',     20,   'mm rearward',    @(c, s) shiftSprung(c, 'x_mm', s)
    'unsprung mass',         'unsprung',    0.5,  'kg per corner',  @(c, s) unsprungAll(c, s)
    'torsional stiffness',   'torsion',     150,  'N m/deg',        @(c, s) setPath(c, {'chassis', 'torsionalStiffness_NmPerDeg'}, c.chassis.torsionalStiffness_NmPerDeg + s)
    'downforce',             'cfdFactor',   0.05, 'x CFD ClA',      @(c, s) setPath(c, {'aero', 'cfdFactor'}, c.aero.cfdFactor + s)
    'drag',                  'CdA',         0.05, 'x CdA',          @(c, s) setPath(c, {'aero', 'CD'}, c.aero.CD * (1 + s))
    'aero balance',          'cop',         0.02, 'front share',    @(c, s) setPath(c, {'aero', 'CoP_front_frac'}, c.aero.CoP_front_frac + s)
    'final drive',           'finalDrive',  0.2,  'ratio',          @(c, s) setPath(c, {'powertrain', 'driveline', 'final_drive'}, c.powertrain.driveline.final_drive + s)
    'tyre grip',             'muY',         0.02, 'x muY',          @(c, s) grip(c, p0, s)
    'driver skill',          'driverSkill', 0.01, 'of envelope',    @(c, s) setPath(c, {'driver', 'skill'}, c.driver.skill + s)
    };
V = cell2struct(L, {'name', 'id', 'step', 'unit', 'fn'}, 2)';
end

function t = direction(dU, h, v)
if ~isfinite(dU), t = ''; return, end
if dU > 0
    t = sprintf('more is better (+%.2f pts per +%g %s)', dU * h, h, v.unit);
else
    t = sprintf('less is better (%+.2f pts per +%g %s)', dU * h, h, v.unit);
end
end

function c = rederive(c)
if isfield(c.mass, 'fromComponents'), c.mass = rmfield(c.mass, 'fromComponents'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
c = carRederiveTotals(c);
end
function c = compRow(c, prefix, f, s)
C = c.mass.components; i = find(startsWith({C.name}, prefix), 1);
if isempty(i), error('MRSolve:sensitivities:row', 'No mass row starts with ''%s''.', prefix); end
C(i).(f) = C(i).(f) + s; c.mass.components = C; c = rederive(c);
end
function c = massAtCG(c, s)
% a ballast row of s kg AT the current CG (s < 0 removes mass there): the CG does not move, only the mass does
C = c.mass.components; m = [C.mass_kg];
r = C(1); r.name = 'ballast at the CG (sensitivity)'; r.mass_kg = s; r.sprung = true;
r.x_mm = sum(m .* [C.x_mm]) / sum(m); r.y_mm = sum(m .* [C.y_mm]) / sum(m); r.z_mm = sum(m .* [C.z_mm]) / sum(m);
for f = {'Ixx_kgm2', 'Iyy_kgm2', 'Izz_kgm2'}, if isfield(r, f{1}), r.(f{1}) = 0; end, end
C(end + 1) = r; c.mass.components = C; c = rederive(c);
end
function c = shiftSprung(c, f, s)
C = c.mass.components;
for i = 1:numel(C), if C(i).sprung, C(i).(f) = C(i).(f) + s; end, end
c.mass.components = C; c = rederive(c);
end
function c = unsprungAll(c, s)
C = c.mass.components;
for i = 1:numel(C), if ~C(i).sprung, C(i).mass_kg = C(i).mass_kg + s; end, end
c.mass.components = C; c = rederive(c);
end
function c = setPath(c, p, v)
c = setfield(c, p{:}, v);
end
function c = grip(c, p0, s)
c.tires = tireFromPhysical(c.tires, struct('muY', (1 + s) * p0.muY));
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct();
def.name = 'sensitivities';
def.deps = {'fn:fsScoreCar', 'fn:buildCar', 'fn:carRederiveTotals', 'fn:tireFromPhysical', 'fn:tirePhysicalParams', ...
    'aero', 'brakes', 'car', 'chassis', 'kinematics', 'lapsim', 'mass', 'opt', 'powertrain', 'rules', 'scoring', ...
    'steering', 'structure', 'sweep', 'tires', 'track', 'util', 'vd'};
def.needs = {};
def.options = {'ctx', 'fidelity', 'bars', 'variables', 'steps'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
if ~strcmp(spec.kind, 'name')
    error('MRSolve:sensitivities:spec', 'Stage sensitivities needs a spec NAME (buildCar(''%s'')).', spec.id);
end
in = struct();
in.fidelity = lower(char(getfield_or(sopts, 'fidelity', 'qss')));
in.bars = lower(char(getfield_or(sopts, 'bars', 'frozen')));
if ~ismember(in.bars, {'frozen', 'free'})
    error('MRSolve:sensitivities:bars', 'stageOpts.sensitivities.bars must be ''frozen'' or ''free''.');
end
in.variables = getfield_or(sopts, 'variables', {});
if ischar(in.variables) || isstring(in.variables), in.variables = cellstr(in.variables); end
in.steps = getfield_or(sopts, 'steps', struct());
c = getfield_or(sopts, 'ctx', 'FS2027_ctx_v2c');
if isstruct(c), in.ctx = c;
else
    file = fullfile(rc.codeRoot, 'data', 'scoring', [char(c) '.mat']);
    if ~isfile(file), error('MRSolve:sensitivities:ctxMissing', 'Scoring context %s not found (%s).', char(c), file); end
    L = load(file, 'ctx'); in.ctx = L.ctx;
end
if ~strcmp(scoringContextHash(in.ctx), in.ctx.hash)
    error('MRSolve:sensitivities:ctxHash', 'Scoring context %s: its hash does not match its content.', in.ctx.name);
end
key = struct('ctxName', in.ctx.name, 'ctxHash', in.ctx.hash, 'fidelity', in.fidelity, 'bars', in.bars, ...
    'variables', {in.variables}, 'steps', in.steps);
end

function g = gate(out)
bad = ~cellfun(@isempty, {out.rows.error});
w = [arrayfun(@(r) sprintf('%s: %s', r.name, r.error), out.rows(bad), 'UniformOutput', false), out.notes];
g = struct('pass', ~any(bad) && ~isempty(out.rows), ...
    'message', sprintf('%d of %d levers scored (bars %s at %s N m/deg, %s)', nnz(~bad), numel(bad), out.bars, ...
        mat2str(out.barsAt, 4), out.ctx.name), ...
    'metrics', struct('nLevers', numel(bad), 'nFailed', nnz(bad), 'baselineUncapped', out.baseline.uncapped), ...
    'warnings', {w});
end

function s = summary(out)
s = struct('specId', out.specId, 'ctx', out.ctx, 'fidelity', out.fidelity, 'bars', out.bars, 'barsAt', out.barsAt, ...
    'baseline', out.baseline, 'rows', out.rows, 'notes', {out.notes}, 'timing_s', out.timing.total_s);
end
