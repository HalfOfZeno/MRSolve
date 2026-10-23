function pose = solveTravelR(c, travel, rack)
%SOLVETRAVELR Solve the ranked corner at wheel-centre travels (mm, + bump)
% and rack displacements (mm): travel is mapped to lower-arm rotation on a
% dense grid at zero rack, then every pose is solved exactly.
if nargin < 3, rack = 0; end
grid = deg2rad(-30:0.25:30).';
ref = solveCornerR(c, grid, 0);
z = ref.WC(:,3) - c.wheel.center(3);
ok = ref.valid & [true; diff(z) > 0];
thetaL = NaN(numel(travel), 1);
if nnz(ok) > 1
    thetaL = interp1(z(ok), grid(ok), travel(:), 'linear', NaN);
end
[T, R] = ndgrid(thetaL, rack(:));
pose = solveCornerR(c, T(:), R(:));
pose.targetTravel = repmat(travel(:), numel(rack), 1);
end
