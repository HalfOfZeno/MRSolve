function C = mhbRelease(X, E, lab, rel)
%MHBRELEASE End releases for beam elements (19 Nov 2026, removable main-hoop-brace study; SHADOW runs/_dev/mhb).
%   C = mhbRelease(X, E, lab, rel)   C{e} = 12 x r matrix of released LOCAL end-DOF directions of element e ([] = welded)
%   rel(k).lab   element label as bfeBuild writes it (e.g. 'MB-CT', 'MB_-CT_')
%   rel(k).end   1 (first node of the label) or 2
%   rel(k).type  'ball'  : both bending rotations free at that end (torsion kept)
%                'hinge' : rotation about rel(k).axis (1 x 3, car axes) free at that end (a single bolt in a clevis)
% The solver removes the released direction by static condensation: k' = k - k C (C' k C)^-1 C' k, i.e. the element end
% may rotate freely about that direction and carries no moment about it. Local axes as bfeElement / frameFE beamK.
C = cell(size(E, 1), 1);
for k = 1:numel(rel)
    e = find(strcmp(lab(:), rel(k).lab)); if isempty(e), error('mhbRelease:lab', 'no element %s', rel(k).lab); end
    for ee = e(:)'
        xa = X(E(ee, 1), :); xb = X(E(ee, 2), :); ex = (xb - xa) / norm(xb - xa); ref = [0 0 1]; if abs(dot(ex, ref)) > 0.9, ref = [0 1 0]; end
        ey = cross(ref, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez]; r0 = 3 + 6 * (rel(k).end - 1);
        switch rel(k).type
            case 'ball', c = zeros(12, 2); c(r0 + 2, 1) = 1; c(r0 + 3, 2) = 1;
            case 'hinge', c = zeros(12, 1); c(r0 + (1:3), 1) = lam * rel(k).axis(:) / norm(rel(k).axis);
            otherwise, error('mhbRelease:type', 'unknown release %s', rel(k).type);
        end
        C{ee} = [C{ee}, c];
    end
end
end
