function [x, lb, ub, unpack] = rankedCornerVariables(c, rp)
%RANKEDCORNERVARIABLES Pack the 24 corner hardpoint coordinates (ball joint
% + two mounts per wishbone, tie rod outer / inner) into a vector with
% bounds, and return unpack(x) -> corner. Chassis pickups are held just
% outside the frame side (chassisHalfWidth + pickupStandoff in Y) and inside
% the side-structure height band in Z; upright points inside the wheel.
names = {'upper','bj'; 'upper','mf'; 'upper','mr'; 'lower','bj'; 'lower','mf'; 'lower','mr'; 'tie','outer'; 'tie','inner'};
wc = c.wheel.center;
side = rp.chassisHalfWidth + rp.pickupStandoff;
height = [rp.sisFloorHeight, rp.sisFloorHeight + rp.sisHeight];
upright = [wc(2) - 135, wc(2) - 5];
mount = [wc(1) - 400, wc(1) + 400; side; height];
box = {[wc(1) + [-60 60]; upright; wc(3) + [30 125]]
       mount
       mount
       [wc(1) + [-60 60]; upright; wc(3) + [-125 -30]]
       mount
       mount
       [wc(1) + [-150 150]; wc(2) - 150, wc(2) - 5; wc(3) + [-125 125]]};
if strcmp(c.axle, 'front')
    % the rack lives AHEAD of the front hoop (14 Oct 2026): keeps the tie-rod
    % inner point out of the cockpit side-structure zone by construction, so
    % no stage can park it on that zone's boundary where the later stages
    % (bump steer, Ackermann) cannot pull it back across the infeasible gap
    xMax = wc(1) + 250; xMin = wc(1) - 250;
    if getfield_or(rp, 'rackAheadOfFrontHoop', true), xMax = min(xMax, rp.frontHoopX - 10); end
    % the team's packaging box for the rack (25 Oct 2026, car.steering.rackXRange_mm,
    % X from the front axle, + rearward): the 25 Oct MR001 run put the rack
    % 217 mm ahead of the axle - legal, but at the front bulkhead / pedal box
    rx = getfield_or(rp, 'rackXRange', []);
    if numel(rx) == 2, xMin = max(xMin, wc(1) + rx(1)); xMax = min(xMax, wc(1) + rx(2)); end
    box{8} = [xMin, xMax; 150, side(2); height];
else
    box{8} = mount;
end
% per-point overrides (rp.cornerBox, 26 Oct 2026): a frame node the team
% fixed, or a packaging box (the MR002 rack: X -290..-150, |Y| <= 135, Z ~215)
cb = getfield_or(rp, 'cornerBox', struct());
if isstruct(cb) && ~isempty(fieldnames(cb))
    for k = 1:8
        f = [names{k,1} '_' names{k,2}];
        if isfield(cb, f) && ~isempty(cb.(f))
            v = cb.(f); if size(v, 1) == 1, v = [v; v]; end     % a 1x3 fixes the point
            box{k} = v.';                                        % 3x2 [lo hi]
        end
    end
end
B = cell2mat(box);
lb = B(:,1).';
ub = B(:,2).';
x = zeros(1, 24);
for k = 1:8
    x(3*k-2:3*k) = c.(names{k,1}).(names{k,2});
end
x = min(max(x, lb), ub);
unpack = @(v) place(c, names, v);
end

function c = place(c, names, v)
for k = 1:8
    c.(names{k,1}).(names{k,2}) = v(3*k-2:3*k);
end
end
