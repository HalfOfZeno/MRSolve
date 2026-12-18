function [cs, hmF, hmR] = pullVariant(cs, hmF, hmR)
%PULLVARIANT The PULLROD variant of a corner job (17 Nov 2026, user: "push and pull rods"). The rod's outer end moves
% onto the upper wishbone just inboard of the ball joint (solveCornerR c.pushrod.arm = 'upper'); the rocker moves to the
% LOWER pickup node of the same leg pair (the pull analogue of C5's RURAI / FUFAI rule: front FLFAI node PL, rear RLRAI
% node PB), starting 31 mm inboard of it (the node window centre for an N / C host); the damper chassis eye keeps its host
% list. The actuation solve then places everything (this is only the start).
hmF.hosts.pivot = {'PL'}; hmR.hosts.pivot = {'PB'};
for f = {'geometry.hpFront', 'geometry.hpRear'}
    k = find(strcmp(cs(:, 1), f{1})); hp = cs{k, 2};
    ubj = hp.upper.ballJoint0; leg = hp.lower.legPoints; sideY = sign(ubj(2));
    if strcmp(f{1}, 'geometry.hpFront'), node = leg(1, :) - [0 29.8 0]; else, node = [leg(2, 1) 255 leg(2, 3)]; end
    piv = node - [0 31 0] * sideY;
    hp.pushrod.attachedTo = 'upper'; hp.pushrod.inboardOnArm = ubj - [0 40 25] * diag([1 sideY 1]);
    hp.bellcrank.pivot = piv; hp.bellcrank.axisDir = [1 0 0];
    hp.bellcrank.pushrodArmPoint0 = piv + [0 25 45] .* [1 sideY 1]; hp.bellcrank.damperArmPoint0 = piv + [0 -35 40] .* [1 sideY 1];
    cs{k, 2} = hp;
end
end
