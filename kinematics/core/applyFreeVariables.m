function hp = applyFreeVariables(hpBase, fieldPaths, x)
%APPLYFREEVARIABLES Inverse of config/hardpointFreeVariables.m's packing:
%   writes vector x (3 numbers per fieldPaths entry, same order as
%   fieldPaths) into a copy of hpBase's named point fields. Used by
%   main/optimizeHardpoints.m to turn every numeric optimizer iterate back
%   into a real hardpoint struct the rest of this project's solver
%   (core/runCornerSweep.m etc.) can consume unchanged.
hp = hpBase;
idx = 1;
for k = 1:numel(fieldPaths)
    xyz = x(idx:idx+2);
    idx = idx + 3;
    hp = setNestedField(hp, fieldPaths{k}, xyz);
end
end

function s = setNestedField(s, path, value)
parts = strsplit(path, '.');
s = setNestedFieldRecurse(s, parts, value);
end

function s = setNestedFieldRecurse(s, parts, value)
if numel(parts) == 1
    s.(parts{1}) = value;
else
    s.(parts{1}) = setNestedFieldRecurse(s.(parts{1}), parts(2:end), value);
end
end
