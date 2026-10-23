function grid = runSteerBumpGrid(hp, d, thetaLVec, rackVec)
%RUNSTEERBUMPGRID Solve the corner across a 2-D grid of (bump travel x
%   steer input) simultaneously - the combined condition the wheel is
%   ACTUALLY in mid-corner (turned AND compressed/extended), which a 1-D
%   bump-only sweep or a 1-D steer-only sweep (computeAckermannSweep) each
%   only see one axis of. This is what catches, for example, bump steer
%   that only becomes severe at large steer angles, or a tie-rod that only
%   nears the wheel/tyre envelope when both steer and bump are near their
%   limits together.
%
%   Continuation seeding strategy (2-D version of the same idea used
%   throughout this project), outward from the ride-height / zero-rack
%   cell (i0, j0), where the reference pose is exact: first the j0 column
%   is marched outward in thetaL (up, then down), then every row is marched
%   outward in rack from its j0 cell (right, then left), each cell seeded
%   from its already-solved neighbour on the side toward (i0, j0). CHANGED
%   2026-09-24 (independent review R1-S3): it used to start at the (droop,
%   full-rack) corner with no seed, so which extreme cells "failed" depended
%   on the sweep direction.
nT = numel(thetaLVec);
nR = numel(rackVec);
grid = struct();
grid.thetaL = thetaLVec;
grid.rack = rackVec;
grid.pose = cell(nT, nR);
grid.converged = false(nT, nR);
grid.camberDeg = nan(nT, nR);
grid.toeDeg = nan(nT, nR);
grid.thetaBc = nan(nT, nR);       % bellcrank angle (continued like the pose), if any
hasBc = isfield(hp, 'pushrod') && isfield(hp, 'bellcrank');

[~, i0] = min(abs(thetaLVec));
[~, j0] = min(abs(rackVec));
for i = [i0:nT, i0-1:-1:1]                 % centre column, outward in thetaL
    if i == i0
        from = [];
    elseif i > i0
        from = [i-1, j0];
    else
        from = [i+1, j0];
    end
    solveCell(i, j0, from);
end
for i = 1:nT                               % each row, outward in rack
    for j = [j0+1:nR, j0-1:-1:1]
        if j > j0, solveCell(i, j, [i, j-1]); else, solveCell(i, j, [i, j+1]); end
    end
end

    function solveCell(i, j, from)
        guess = [];  bcGuess = [];
        if ~isempty(from) && grid.converged(from(1), from(2))
            guess = poseToGuess(grid.pose{from(1), from(2)});
            if ~isnan(grid.thetaBc(from(1), from(2))), bcGuess = grid.thetaBc(from(1), from(2)); end
        end
        [pose, flags] = solveCornerPose(hp, d, thetaLVec(i), rackVec(j), guess);
        grid.pose{i, j} = pose;
        grid.converged(i, j) = flags.converged;
        if flags.converged
            [grid.camberDeg(i,j), grid.toeDeg(i,j)] = computeCamberToe(pose.spinAxis, hp.side);
            if hasBc   % bellcrank continued across the grid too (review R2-S6)
                [thBc, ~, convBc] = solveBellcrank(hp, d, getPushrodInboardPoint(hp, pose), bcGuess);
                if convBc, grid.thetaBc(i, j) = thBc; end
            end
        end
    end
end
