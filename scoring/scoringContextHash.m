function h = scoringContextHash(ctx)
%SCORINGCONTEXTHASH Content hash that seals a scoring context (buildScoringContext).
%
%   h = scoringContextHash(ctx)     16-character hex string (util/contentHash -> util/structHash)
%
% Hashed: every field of ctx EXCEPT ctx.hash (the seal itself) and ctx.provenance (file paths, file dates, build time,
% MATLAB version, derivation notes - where the numbers came from, not the numbers). So two builds from the same data give
% the same hash on any machine, and changing any number the scorer reads (a Tmin, Vc, a course point, a rule constant,
% the bar box, a scoring-car convention) changes it. fsScoreCar recomputes this and refuses a context whose ctx.hash
% does not match.
if ~isstruct(ctx) || ~isscalar(ctx)
    error('scoringContextHash:ctx', 'ctx must be a scalar struct (buildScoringContext output).');
end
c = ctx;
for f = {'hash', 'provenance'}
    if isfield(c, f{1}), c = rmfield(c, f{1}); end
end
h = contentHash(c);
end
