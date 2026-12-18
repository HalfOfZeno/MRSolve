% pr_setup.m (script; 20 Nov 2026, SHADOW runs/_dev/pullrod) - front actuation re-solve set-up on the ISSUED frame r6.3b.
% = hosts11 h11_setup (constraint set of F04G) + (1) real frame r6.3b (runs/_dev/mhb/final/r6p3b_final.mat as r61.Ms) + (2) the FUFAI tab plates of tabs_r6p3b
% as two pseudo-tubes (r 12 = half plate width, bolt centre -> foot) + (3) the footwell keep-out (cockpit r0 CSV: capsules -> keepOutClouds, boxes -> keepOutBoxes)
% + (4) the lead's rocker targets as rows: minTransmissionAngle_deg 75 (rod-to-arm-tangent <= 15 deg), rodEndMisalign 5 (rods within 5 deg of the rocker plane).
% Needs AXLE = 'front' and optionally PR_PULL = true (pullrod: low actuation box, floor / bulkhead host nodes).
PR = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod'; AXLE = 'front';
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11', '-begin'); rehash path;
h11_setup;
addpath(PR, '-begin'); rehash path;
pr_F = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\final\r6p3b_final.mat'); r61 = struct('Ms', pr_F.F6.M); save(fullfile(PR, 'r6p3b_as_r61.mat'), 'r61');
pr_car0 = h11_car(Lq, S, cs, cc); pr_rp0 = rankedParams(pr_car0, 'front'); pr_c0 = hpToCorner(pr_car0.geometry.hpFront, pr_rp0, 'front');
[~, pr_lb, pr_ub] = rankedActuationVariables(pr_c0, pr_rp0); pr_reg = [min(reshape(pr_lb, 3, []), [], 2), max(reshape(pr_ub, 3, []), [], 2)];
if exist('PR_PULL', 'var') && PR_PULL, pr_reg = [min(pr_reg(:, 1), [-650; 0; 60]), max(pr_reg(:, 2), [100; 600; 450])]; end
RFb = mr003RealFrame('front', hmF, pr_reg, struct('frameFile', fullfile('..', 'pullrod', 'r6p3b_as_r61.mat')));
pr_P = readtable('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3b\tabs_plates.csv', 'TextType', 'string'); pr_P = pr_P(pr_P.pickup == "FUFAI" & pr_P.side == "L", :);
pr_mn = {' (mirror image)', ''};
for k = 1:height(pr_P)
    C = [pr_P.cx(k) pr_P.cy(k) pr_P.cz(k)]; n = [pr_P.nx(k) pr_P.ny(k) pr_P.nz(k)]; F = C - n * (pr_P.lever_mm(k) + 2);
    for m = [1 -1], RFb.T(end + 1, :) = [C .* [1 m 1], F .* [1 m 1], 12]; RFb.names{end + 1, 1} = sprintf('FUFAI plate %s%s', pr_P.plate(k), pr_mn{(m > 0) + 1}); end
end
pr_K = readtable('C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\cockpit\MR003_footwell_keepout.csv', 'TextType', 'string', 'CommentStyle', '#', 'Delimiter', ',');
pr_cl = getfield_or(pr_rp0, 'keepOutClearance', 15); pr_kc = getfield_or(pr_rp0, 'keepOutClouds', []); pr_kb = getfield_or(pr_rp0, 'keepOutBoxes', {}); if isempty(pr_kc), pr_kc = struct('name', {}, 'P', {}, 'r', {}); end
for k = 1:height(pr_K)
    A = [pr_K.x1(k) pr_K.y1(k) pr_K.z1(k)]; B = [pr_K.x2(k) pr_K.y2(k) pr_K.z2(k)];
    if pr_K.type(k) == "CAPSULE", s = linspace(0, 1, max(2, ceil(norm(B - A) / 5) + 1)).'; P = A + s .* (B - A); pr_kc(end + 1) = struct('name', char("FW_" + pr_K.id(k)), 'P', [P; P .* [1 -1 1]], 'r', pr_K.r_mm(k) + pr_K.margin_mm(k) - pr_cl); %#ok<SAGROW>
    else, ex = pr_K.margin_mm(k) - pr_cl; pr_kb{end + 1} = [min(A(1), B(1)) - ex, max(A(1), B(1)) + ex; min(A(2), B(2)) - ex, max(A(2), B(2)) + ex; min(A(3), B(3)) - ex, max(A(3), B(3)) + ex]; end %#ok<SAGROW>
end
cc.actuationExtra.front.realFrame = RFb; cc.actuationExtra.front.keepOutClouds = pr_kc; cc.actuationExtra.front.keepOutBoxes = pr_kb;
cc.actuationExtra.front.minTransmissionAngle_deg = 75; cc.actuationExtra.front.rodEndMisalign = 5; cc.actuationExtra.front.rowsVersion = 'pullrod r1 (20 Nov 2026: r6.3b, FUFAI plates, footwell, mu >= 75, out of plane <= 5)';
if exist('PR_PULL', 'var') && PR_PULL
    cc.actuationExtra.front.realFrame.hm.hosts = struct('pivot', {{'PL', 'BB', 'PX'}}, 'damper', {{'BB', 'PL', 'PX', 'BT'}});
    cc.actuationExtra.front.actuationBox = [-650 -100; 60 330; 60 330];
end
fprintf('pr_setup: %d tubes (incl. %d FUFAI plate pseudo-tubes), %d keep-out clouds, %d boxes; keepOutClearance %g; footwell rows %d\n', size(RFb.T, 1), 2 * height(pr_P), numel(pr_kc), numel(pr_kb), pr_cl, height(pr_K));
