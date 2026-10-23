function val = getfield_or(s, field, default)
%GETFIELD_OR Return s.(field) if it exists and is non-empty, else default.
% Small utility used by main_FSAE_LTS.m to pull an optional per-event
% `bench` sub-struct out of a top-level bench struct without erroring
% when the team hasn't supplied one yet (added 2026-09-23 alongside the
% points-scoring layer, gap 1 of the 5-item completeness menu).
%
%   val = getfield_or(s, field, default)

if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = default;
end

end
