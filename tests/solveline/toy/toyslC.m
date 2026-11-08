function out = toyslC(spec, in, rc) %#ok<INUSD>
%TOYSLC Toy stage C: w = z(B) + 1. Option counterFile.
if nargin == 0
    out = struct('name', 'C', 'deps', {{}}, 'needs', {{'B'}}, 'options', {{'counterFile'}});
    return
end
if isfield(in.opts, 'counterFile'), toyslCount(in.opts.counterFile, 'C'); end
out = struct('w', in.up.B.z + 1);
end
