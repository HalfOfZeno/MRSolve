function out = stageImportMonteCarlo(spec, in, rc)
%STAGEIMPORTMONTECARLO Import stage named 'monteCarlo' (22 Nov 2026, SHADOW runs/_dev/dash3; 'import3' solveline): a FINISHED
% Monte Carlo of a scored car (runs/_dev/mhb/rad/mc_mr003_*.mat: F Z X Y P M looE uc cp pe vs, written by mc_mr003_d*.m with
% the stageMonteCarlo method: CCF design, quadratic surrogate of every event time, 20000 seeded samples, leave-one-out gate),
% shaped like a stageMonteCarlo output so viewMonteCarlo / the Robustness page draw it. It never scores.
% OPTIONS .mcFile (default runs/_dev/mhb/rad/mc_mr003_d2.mat), .note (text), .seed (default 1)
if nargin == 0, out = definition(); return, end
rc.progress(0, 'reading the Monte Carlo record');
L = load(in.files.mc); F = L.F; k = numel(F);
for j = 1:k, if ~isfield(F, 'source') || isempty(F(j).source), F(j).source = ''; end, end
n = size(L.X, 1); uc = L.uc(:); cp = L.cp(:); pe = L.pe;
st = @(x) struct('mean', mean(x), 'sd', std(x), 'P10', qq(x, 0.1), 'P50', qq(x, 0.5), 'P90', qq(x, 0.9), 'nominal', NaN, 'nominalSurrogate', NaN);
names = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'}; pec = struct('names', {names}, 'P10', NaN(1, 4), 'P50', NaN(1, 4), 'P90', NaN(1, 4), 'mean', mean(pe, 1));
for e = 1:4, pec.P10(e) = qq(pe(:, e), 0.1); pec.P50(e) = qq(pe(:, e), 0.5); pec.P90(e) = qq(pe(:, e), 0.9); end
rms = NaN(1, size(L.Y, 2)); if isfield(L.M, 'loo'), rms = sqrt(mean(L.M.loo .^ 2, 1)); end
out = struct('specId', spec.id, 'specHash', spec.hash, 'ctx', 'FS2027_ctx_v2c', 'fidelity', 'qss, imported', ...
    'factors', F, 'design', sprintf('face-centred central composite, %d factors, %d cars (imported from %s)', k, n, relName(in.files.mc, rc.codeRoot)), ...
    'Z', L.Z, 'X', L.X, 'points', struct('uncapped', L.P.uncapped(:), 'capped', L.P.capped(:), 'cappedWithEff', NaN(n, 1), 'bars', NaN(n, 2), 'boundActive', false(n, 1)), ...
    'responses', struct('names', {arrayfun(@(i) sprintf('response %d', i), 1:size(L.Y, 2), 'UniformOutput', false)}, 'Y', L.Y, 'lapLength_m', []), ...
    'surrogate', struct('rmsLoo', rms), 'loo', struct('uncappedErr_pts', L.looE(:), 'cappedErr_pts', NaN(n, 1)), ...
    'mc', struct('N', numel(uc), 'seed', in.seed, 'Xs', [], 'uncapped', uc, 'capped', cp, 'cappedWithEff', NaN(size(cp)), 'perEventCapped', pe), ...
    'stats', struct('uncapped', st(uc), 'capped', st(cp), 'perEventCapped', pec), 'varianceShare', L.vs(:)' / sum(L.vs), ...
    'factorWarnings', {{'tyre grip held at nominal (tires.gripUncertainty.active = false) until the TTC data arrive'}}, ...
    'independence', 'Factors sampled independently (no evidence for a CFD lift / drag error correlation).', 'note', in.note);
rc.progress(1, 'done');
end
function def = definition()
def = struct('name', 'monteCarlo', 'deps', {{}}, 'needs', {{}}, 'options', {{'mcFile', 'note', 'seed'}}, 'inputs', @inputs, 'gate', @gate, 'summary', @summary);
end
function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
f = fieldOr(sopts, 'mcFile', fullfile(rc.codeRoot, 'runs', '_dev', 'mhb', 'rad', 'mc_mr003_d2.mat')); f = char(f);
if ~isfile(f), error('MRSolve:importMonteCarlo:file', 'Monte Carlo record not found: %s', f); end
in = struct('files', struct('mc', f), 'note', char(fieldOr(sopts, 'note', '')), 'seed', fieldOr(sopts, 'seed', 1));
key = struct('files', slHashFiles({f}, rc.codeRoot));
end
function g = gate(out)
e = max(abs(out.loo.uncappedErr_pts)); s = out.stats;
g = struct('pass', e <= 3, 'message', sprintf('IMPORT of a Monte Carlo (%d samples): capped P10 %.1f P50 %.1f P90 %.1f | uncapped P10 %.1f P50 %.1f P90 %.1f | LOO max %.2f pts (gate 3)', ...
    out.mc.N, s.capped.P10, s.capped.P50, s.capped.P90, s.uncapped.P10, s.uncapped.P50, s.uncapped.P90, e), 'metrics', struct('looMax_pts', e), 'warnings', {out.factorWarnings});
end
function s = summary(out)
s = struct('fidelity', out.fidelity, 'capped', out.stats.capped, 'uncapped', out.stats.uncapped, 'imported', true);
end
function v = qq(x, p)
x = sort(x(:)); n = numel(x); r = min(max(p * n + 0.5, 1), n); lo = floor(r); hi = ceil(r); v = (1 - (r - lo)) * x(lo) + (r - lo) * x(hi);
end
function v = fieldOr(s, f, d), if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end, end
function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/']; if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
