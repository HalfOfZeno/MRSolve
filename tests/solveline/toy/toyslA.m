function out = toyslA(spec, in, rc)
%TOYSLA Toy stage A: y = spec.x + toyslDep(k). Options k, counterFile, fail, cancelDuring, payload (ignored).
if nargin == 0
    out = struct('name', 'A', 'deps', {{'fn:toyslDep'}}, 'options', {{'k', 'counterFile', 'fail', 'cancelDuring', 'payload'}}, ...
        'summary', @(o) struct('y', o.y, 'ctx', struct('name', 'toyctx', 'hash', '0123456789abcdef')));
    return
end
o = in.opts;
if isfield(o, 'counterFile'), toyslCount(o.counterFile, 'A'); end
if isfield(o, 'fail') && o.fail, error('toy:fail', 'toy stage A failed on purpose'); end
if isfield(o, 'cancelDuring') && o.cancelDuring
    fid = fopen(rc.cancelFile, 'w'); fprintf(fid, 'cancel\n'); fclose(fid);
end
k = 1; if isfield(o, 'k'), k = o.k; end
rc.progress(0.5, 'half way');
out = struct('y', spec.value.x + toyslDep(k));
end
