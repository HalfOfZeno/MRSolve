function [matFile, jsonFile] = saveScoringContext(ctx, outDir)
%SAVESCORINGCONTEXT Write a sealed scoring context to disk: <outDir>/<ctx.name>.mat (variable ctx) and a human-readable
% provenance sidecar <outDir>/<ctx.name>.json.
%
%   [matFile, jsonFile] = saveScoringContext(ctx)           outDir = <repo>/data/scoring
%   [matFile, jsonFile] = saveScoringContext(ctx, outDir)
%
% ctx.name is 'FS2027_ctx_v2' for the default (FSAA26-CV) context, 'FS2027_ctx_v2_legacyFSG26' for the legacy one
% (or opts.name of buildScoringContext).
% The seal is checked first (scoringContextHash(ctx) must equal ctx.hash), so a modified context is never saved.
% Load it back with  L = load(matFile, 'ctx'); ctx = L.ctx;  (fsScoreCar re-checks the hash on every call).
% The .json holds everything except the course geometry (ctx.tracks, summarised: count and length per event); the
% per-course table ctx.courses (slug, kind, weights, reference / winner speeds) and ctx.courseTmin are included.
if nargin < 2 || isempty(outDir), outDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'scoring'); end
if ~isstruct(ctx) || ~isfield(ctx, 'hash') || ~isfield(ctx, 'name')
    error('saveScoringContext:ctx', 'ctx must be a buildScoringContext output (fields hash, name).');
end
h = scoringContextHash(ctx);
if ~strcmp(h, ctx.hash)
    error('saveScoringContext:hash', 'ctx.hash %s does not match its content (%s): the context was modified after it was built.', ctx.hash, h);
end
if ~isfolder(outDir), mkdir(outDir); end
matFile = fullfile(outDir, [ctx.name '.mat']);
jsonFile = fullfile(outDir, [ctx.name '.json']);
save(matFile, 'ctx', '-v7');
J = rmfield(ctx, 'tracks');
for ev = fieldnames(ctx.tracks)'
    trs = ctx.tracks.(ev{1}); len = nan(1, numel(trs));
    for k = 1:numel(trs), if isfield(trs{k}, 'length'), len(k) = trs{k}.length; end, end
    J.tracksSummary.(ev{1}) = struct('nCourses', numel(trs), 'length_m', len);
end
fid = fopen(jsonFile, 'w');
if fid < 0, error('saveScoringContext:write', 'Cannot write %s', jsonFile); end
closer = onCleanup(@() fclose(fid));
fprintf(fid, '%s\n', jsonencode(J, 'PrettyPrint', true));
end
