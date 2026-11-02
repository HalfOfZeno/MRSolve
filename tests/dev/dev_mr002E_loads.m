% dev_mr002E_loads: link forces and chassis pickup loads of the MR002E corners per 1 kN of tyre force at the contact patch (static ride pose).
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
Bb = load(fullfile(root, 'reports', 'MR002_revD', 'MR002_revD_rear_b.mat')); car = carMR002(); hpF = car.geometry.hpFront; hpR = Bb.hpRear;
fid = fopen(fullfile(root, 'reports', 'MR002_revD', 'MR002E_pickup_loads_per_kN.txt'), 'w');
fprintf(fid, 'MR002E link forces per 1000 N of tyre force at the contact patch, static ride pose (N, tension +). Left corner. Tyre force on the tyre from the road, car frame: Fx forward-positive as the suite defines it, Fy +Y, Fz up.\nLoad on chassis = the force the suspension applies to the frame at the pickup (car frame, N).\n');
cases = {'lateral Fy=+1000 (outboard)', [0 1000 0]; 'braking Fx=-1000 (patch)', [-1000 0 0]; 'drive Fx=+1000 (patch)', [1000 0 0]; 'vertical Fz=+1000 (bump)', [0 0 1000]};
for ax = 1:3
    if ax == 1, hp = hpF; nm = 'FRONT'; elseif ax == 2, hp = hpR; nm = 'REAR (MR002E)'; else, hp = car.geometry.hpRear; nm = 'REAR (MR002 original)'; end
    d = deriveCornerGeometry(hp); pose = solveCornerPose(hp, d, 0, 0);
    fprintf(fid, '\n===== %s =====\n', nm);
    for k = 1:size(cases, 1)
        F = cornerMemberForces(hp, d, pose, cases{k, 2}, struct());
        m = F.members; fprintf(fid, '%-30s upperF %8.0f upperR %8.0f lowerF %8.0f lowerR %8.0f tie %8.0f pushrod %8.0f damper %8.0f\n', cases{k, 1}, m.upperFront, m.upperRear, m.lowerFront, m.lowerRear, m.tieRod, m.pushrod, m.damper);
    end
end
fclose(fid); disp('loads ok');
