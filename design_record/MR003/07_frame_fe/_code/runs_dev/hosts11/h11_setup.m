% H11_SETUP (script; 19 Nov 2026, solves F04G / R05B). Needs AXLE = 'front' | 'rear' in the workspace.
% The constraint set of the reference jobs, reproduced by running the reference job text itself: the preamble of
% runs/_dev/hosts10/R06A_probe_job.m up to its probe section (paths tube125, hosts .. hosts9; layout L04B; cc; cs with the
% F04F front corner). For the front the upright radius floor is 60 as in tests/results/solve_F04F_job.m (rear 70).
% Then: hosts10 and hosts11 first on the path, rear seed = the R05A corner, toe-arm row 127 (R05A / R06A), and the REAL
% frame r6.1 (mr003RealFrame) for both axles in cc.actuationExtra.<axle>.realFrame -> cornerConstraints copies every
% field of actuationExtra.<axle> into car.chassis.actuationKeepOut<Front|Rear> -> rankedParams copies those into rp.
% Optional workspace variables: H11_HPF / H11_HPR = hardpoint structs that replace the F04F / R05A corners.
h11_root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; H11 = fullfile(h11_root, 'runs', '_dev', 'hosts11');
h11_pre = fileread(fullfile(h11_root, 'runs', '_dev', 'hosts10', 'R06A_probe_job.m')); h11_i = strfind(h11_pre, '% ---- R06A probe');
assert(isscalar(h11_i)); h11_pre = h11_pre(1:h11_i - 1); assert(numel(strfind(h11_pre, 'UPRIGHT_R = 70;')) == 1);
if strcmp(AXLE, 'front'), h11_pre = strrep(h11_pre, 'UPRIGHT_R = 70;', 'UPRIGHT_R = 60;'); end
eval(h11_pre);
h11_w = warning('off', 'MATLAB:rmpath:DirNotFound'); rmpath(fullfile(root, 'runs', '_dev', 'frame')); rmpath(fullfile(root, 'runs', '_dev', 'frame2')); warning(h11_w);
addpath(fullfile(root, 'runs', '_dev', 'hosts10'), '-begin'); addpath(H11, '-begin');
h11_J = jsondecode(fileread(fullfile(root, 'runs', '20261117T145619_1b67a2', 'run.json'))); h11_s = h11_J.stages; if iscell(h11_s), h11_s = [h11_s{:}]; end
h11_Q = load(fullfile(root, h11_s(find(strcmp({h11_s.name}, 'corners'), 1)).outputsPath)); hpR05A = h11_Q.out.hp.rear; hpF04F = Z.hpSeedF;
hpF0 = hpF04F; hpR0 = hpR05A;
if exist('H11_HPF', 'var') && isstruct(H11_HPF), hpF0 = H11_HPF; end
if exist('H11_HPR', 'var') && isstruct(H11_HPR), hpR0 = H11_HPR; end
cs(strcmp(cs(:, 1), 'geometry.hpFront'), 2) = {hpF0}; cs(strcmp(cs(:, 1), 'geometry.hpRear'), 2) = {hpR0};
cc.actuationExtra.rear.toeArmMin = 127;
h11_hm = struct('front', hmF, 'rear', hmR); h11_hp = struct('front', 'hpFront', 'rear', 'hpRear'); h11_ax = {'front', 'rear'};
for h11_k = 1:2
    h11_car0 = h11_car(Lq, S, cs, cc); h11_rp = rankedParams(h11_car0, h11_ax{h11_k});
    h11_c = hpToCorner(h11_car0.geometry.(h11_hp.(h11_ax{h11_k})), h11_rp, h11_ax{h11_k});
    [~, h11_lb, h11_ub] = rankedActuationVariables(h11_c, h11_rp);
    h11_reg = [min(reshape(h11_lb, 3, []), [], 2), max(reshape(h11_ub, 3, []), [], 2)];
    cc.actuationExtra.(h11_ax{h11_k}).realFrame = mr003RealFrame(h11_ax{h11_k}, h11_hm.(h11_ax{h11_k}), h11_reg);
    cc.actuationExtra.(h11_ax{h11_k}).rowsVersion = 'hosts11 r3 (19 Nov 2026)';
end
