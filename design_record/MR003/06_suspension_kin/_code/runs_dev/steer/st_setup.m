% st_setup.m (script; 21 Nov 2026, SHADOW runs/_dev/steer) - front steering-only re-solve set-up on the ISSUED r6.3e corner (F05C front, TRI +-144.75).
% = runs/_dev/pullrod/pr_setup.m (hosts11 constraint set, real frame, FUFAI plates, footwell keep-out) with H11_HPF = r6.3e hpFront; then the corner c0, rp,
% the r6.3e front tubes (front_tubes_r6p3e.csv, from the issued skeleton) and the footwell keep-out (MR003_footwell_keepout.csv) for st_eval.
ST = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer'; PR_PULL = false; AXLE = 'front';
st_E = getfield(load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6p3e_final.mat'), 'r63e'); H11_HPF = st_E.car.geometry.hpFront;
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\pr_setup.m'); addpath(ST, '-begin'); rehash path;
st_car = h11_car(Lq, S, cs, cc); st_rp = rankedParams(st_car, 'front'); st_c0 = hpToCorner(H11_HPF, st_rp, 'front');
st_T = readtable(fullfile(ST, 'front_tubes_r6p3e.csv'), 'TextType', 'char');
st_Kt = readtable('C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\cockpit\MR003_footwell_keepout.csv', 'TextType', 'char', 'CommentStyle', '#', 'Delimiter', ',');
st_K = struct('id', {}, 'type', {}, 'p1', {}, 'p2', {}, 'r', {}, 'margin', {});
for k = 1:height(st_Kt), st_K(end + 1) = struct('id', st_Kt.id{k}, 'type', st_Kt.type{k}, 'p1', [st_Kt.x1(k) st_Kt.y1(k) st_Kt.z1(k)], 'p2', [st_Kt.x2(k) st_Kt.y2(k) st_Kt.z2(k)], 'r', st_Kt.r_mm(k), 'margin', st_Kt.margin_mm(k)); end %#ok<SAGROW>
STB = struct('c0', st_c0, 'rp', st_rp, 'T', [st_T.x1 st_T.y1 st_T.z1 st_T.x2 st_T.y2 st_T.z2 st_T.r], 'Tn', {st_T.name}, 'K', st_K);
fprintf('st_setup: TRI %s TRO %s | rackTravel %.2f mm | track %.1f wheelbase %.1f | hairpin outer >= %.2f deg | %d tubes, %d keep-outs\n', mat2str(st_c0.tie.inner, 7), mat2str(st_c0.tie.outer, 7), ...
    st_rp.rackTravel, st_rp.trackFront, st_rp.wheelbase, st_rp.hairpinOuterSteer, size(STB.T, 1), numel(st_K));
