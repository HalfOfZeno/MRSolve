% solve R05B (19 Nov 2026): REAR actuation only (pushrod point on the arm, rocker pivot axis, rocker arm points, damper eye)
% on the R05A rear corner (wishbone / toe-link pickups held), against the REAL frame r6.1 tubes.
% Why: the tab check of r6.1 (runs/_dev/cadpack/tabs/tabs.md 5.2 / 5.3) found the R05A rocker pivot RBCP 14.9 mm from the
% axis of the rear post PB-PM and the damper eye RDCP 12.5 mm from the axis of PB-DLa (both 31.75 OD).
% New rows: runs/_dev/hosts11/evaluateActuationR.m (real-frame block). Start: runs/_dev/hosts11/seed_R05B.mat = feasSeed
% from R05A on the new rows (96 s on the final rows r3, feasible). Front = the F04G result (held), so the direct lap-sim score of this run is
% the car with F04G + R05B. The carSet upright radius floor is one value for both axles (70, the rear's): the front
% corner row reports +10 mm for it, as in the R06A log (the front was solved at its own 60).
H11 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11'; addpath(H11, '-begin'); clear H11_HPF H11_HPR
AXLE = 'rear'; LABEL = 'R05B'; h11_Z = load(fullfile(H11, 'seed_R05B.mat'), 'seedR'); H11_HPR = h11_Z.seedR.hp;
h11_Z = load(fullfile(H11, 'F04G_result.mat'), 'h11_res'); H11_HPF = h11_Z.h11_res.hp;
h11_solve;
