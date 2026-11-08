function R = toyslRegistry(which)
%TOYSLREGISTRY Toy stage registry for tests/solveline (same protocol as solvelineStages).
names = {'toy', 'toyv', 'toym'};
if nargin < 1, R = names; return, end
switch which
    case 'toy'
        T = {'A', 'Toy A', '0', 'toyslA', 4; 'B', 'Toy B', '1', 'toyslB', 4; 'C', 'Toy C', '2', 'toyslC', 4};
    case 'toyv'
        T = {'V', 'Toy with a version field', '0', 'toyslV', 4};
    case 'toym'
        T = {'M', 'Toy with a missing dependency', '0', 'toyslM', 4};
    otherwise
        error('MRSolve:solveline', 'Unknown toy solveline %s.', which);
end
R = cell2struct(T, {'name', 'label', 'planNo', 'fn', 'step'}, 2)';
end
