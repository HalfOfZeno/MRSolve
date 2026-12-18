% solve F04G (19 Nov 2026): FRONT actuation only (pushrod point on the arm, rocker pivot axis, rocker arm points, damper eye)
% on the F04F front corner (wishbone / tie-rod / rack pickups held), against the REAL frame r6.1 tubes.
% Why: the tab check of r6.1 (runs/_dev/cadpack/tabs/tabs.md 5.1) found the F04F rocker pivot FBCP 9.9 mm from the axis
% of BX-PU (31.75 OD), i.e. inside the tube. New rows: runs/_dev/hosts11/evaluateActuationR.m (real-frame block).
% Start: runs/_dev/hosts11/seed_F04G.mat = feasSeed (min of the worst row, SQP) from F04F on the new rows (34 s, feasible).
% Rear held at R05A (not solved here; its report rows are evaluated on the new rear rows and fail, as tabs.md found).
H11 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11'; addpath(H11, '-begin'); clear H11_HPF H11_HPR
AXLE = 'front'; LABEL = 'F04G'; h11_Z = load(fullfile(H11, 'seed_F04G.mat'), 'seedF'); H11_HPF = h11_Z.seedF.hp;
h11_solve;
