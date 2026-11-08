function out = toyslV(spec, in, rc) %#ok<INUSD>
%TOYSLV Toy stage whose definition carries a hand-set version (must be rejected).
if nargin == 0
    out = struct('name', 'V', 'deps', {{}}, 'version', 2);
    return
end
out = struct();
end
