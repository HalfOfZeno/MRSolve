function out = toyslM(spec, in, rc) %#ok<INUSD>
%TOYSLM Toy stage that declares a dependency which does not exist (must be an error, never skipped).
if nargin == 0
    out = struct('name', 'M', 'deps', {{'fn:toyslDoesNotExist'}});
    return
end
out = struct();
end
