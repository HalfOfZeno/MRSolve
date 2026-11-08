function out = toyslB(spec, in, rc) %#ok<INUSD>
%TOYSLB Toy stage B: z = 2 y(A); gate z <= zmax. Options zmax, counterFile.
if nargin == 0
    out = struct('name', 'B', 'deps', {{}}, 'needs', {{'A'}}, 'options', {{'zmax', 'counterFile'}}, ...
        'gate', @(o) struct('pass', o.z <= o.zmax, 'message', sprintf('z = %g (zmax %g)', o.z, o.zmax), 'metrics', struct('z', o.z)));
    return
end
o = in.opts;
if isfield(o, 'counterFile'), toyslCount(o.counterFile, 'B'); end
zmax = Inf; if isfield(o, 'zmax'), zmax = o.zmax; end
out = struct('z', 2 * in.up.A.y, 'zmax', zmax);
end
