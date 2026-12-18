% rr_setup.m (script; 21 Nov 2026, SHADOW runs/_dev/rearact) - REAR actuation re-solve set-up with the lead's ear-host rule.
% = runs/_dev/hosts11/h11_setup (R06A / R05B constraint set, layout L04B) with the r6.3e corners as seeds, then the REAL frame r6.3e (not r6.1) for the rear
% rows (mr003RealFrame on runs/_dev/frame2/r6p3e_final.mat saved as r61), the ear-host rows (rearact/evaluateActuationR.m wrapping the hosts11 rows).
RA = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact'; AXLE = 'rear';
rr_E = getfield(load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6p3e_final.mat'), 'r63e'); r61 = struct('Ms', rr_E.Ms); save(fullfile(RA, 'r6p3e_as_r61.mat'), 'r61');
rr_src = fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11\evaluateActuationR.m'); rr_n = numel(regexp(rr_src, 'function \[d, g, rowNames\] = evaluateActuationR\(', 'once'));
rr_src = regexprep(rr_src, 'function \[d, g, rowNames\] = evaluateActuationR\(', 'function [d, g, rowNames] = evaluateActuationR_h11(', 'once');
rr_f = fopen(fullfile(RA, 'evaluateActuationR_h11.m'), 'w'); fwrite(rr_f, rr_src); fclose(rr_f);
if ~exist('H11_HPR', 'var') || ~isstruct(H11_HPR), H11_HPR = rr_E.car.geometry.hpRear; end
H11_HPF = rr_E.car.geometry.hpFront;
h11_setup; addpath(RA, '-begin'); rehash path; clear evaluateActuationR evaluateActuationR_h11;
rr_car0 = h11_car(Lq, S, cs, cc); rr_rp0 = rankedParams(rr_car0, 'rear'); rr_c0 = hpToCorner(H11_HPR, rr_rp0, 'rear');
[~, rr_lb, rr_ub] = rankedActuationVariables(rr_c0, rr_rp0); rr_reg = [min(reshape(rr_lb, 3, []), [], 2), max(reshape(rr_ub, 3, []), [], 2)];
cc.actuationExtra.rear.realFrame = mr003RealFrame('rear', hmR, rr_reg, struct('frameFile', fullfile('..', 'rearact', 'r6p3e_as_r61.mat')));
cc.actuationExtra.rear.earHost = struct('saddle', 8, 'Lmax', 35, 'centre', 3, 'travelMin', 51.2);
if exist('RR_EH', 'var') && isstruct(RR_EH), fe_ = fieldnames(RR_EH); for k_ = 1:numel(fe_), cc.actuationExtra.rear.earHost.(fe_{k_}) = RR_EH.(fe_{k_}); end, end
cc.actuationExtra.rear.rowsVersion = 'rearact r1 (21 Nov 2026): hosts11 rows on the real frame r6.3e + ear-host rows (saddle 8, lever 35, arms centred 3, forks clear, travel 51.2)';
rr_car = h11_car(Lq, S, cs, cc); rr_rp = rankedParams(rr_car, 'rear'); rr_c = hpToCorner(H11_HPR, rr_rp, 'rear');
fprintf('rr_setup: evaluateActuationR -> %s | h11 copy found %d | rp.earHost %d, rp.realFrame %d (%d tubes, frame %s) | pivot %s halfSpan %g\n', which('evaluateActuationR'), rr_n, isfield(rr_rp, 'earHost'), isfield(rr_rp, 'realFrame'), ...
    size(rr_rp.realFrame.T, 1), rr_rp.realFrame.frame, mat2str(H11_HPR.bellcrank.pivot, 7), H11_HPR.bellcrank.halfSpan);
