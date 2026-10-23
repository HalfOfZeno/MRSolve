function lims = computeSweepBounds(hp, sweep, marginFrac)
%COMPUTESWEEPBOUNDS Fixed [xlim ylim zlim] bounding box covering every pose
%   in a sweep (plus the wheel disc and, if present, the pushrod/bellcrank/
%   damper). Used to keep an animation's axes from rescaling every frame,
%   which otherwise makes the motion look jittery/zooming rather than a
%   clean rigid-body animation.
if nargin < 3
    marginFrac = 0.15;
end
pts = [];
for i = 1:numel(sweep.pose)
    pose = sweep.pose{i};
    R = hp.wheel.staticRadius;
    wc = pose.wheelCenter;
    pts = [pts; pose.UBJ; pose.LBJ; pose.TRO; ...
        wc + [R R R]; wc - [R R R]]; %#ok<AGROW>
    if isfield(hp, 'pushrod')
        pin = getPushrodInboardPoint(hp, pose);
        thBc = sweep.thetaBc(i);
        if ~isnan(thBc)
            bcArm = rotatePointAboutAxis(hp.bellcrank.pushrodArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thBc);
            damArm = rotatePointAboutAxis(hp.bellcrank.damperArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thBc);
            pts = [pts; pin; bcArm; damArm]; %#ok<AGROW>
        end
    end
end
pts = [pts; hp.tie.inner0; hp.upper.axisPoint; hp.lower.axisPoint];
if isfield(hp, 'bellcrank')
    pts = [pts; hp.bellcrank.pivot; hp.damper.chassisPoint];
end

lo = min(pts, [], 1); hi = max(pts, [], 1);
span = max(hi - lo, 1);        % avoid a zero-width axis
pad = marginFrac * span;
lims = [lo(1)-pad(1), hi(1)+pad(1), lo(2)-pad(2), hi(2)+pad(2), lo(3)-pad(3), hi(3)+pad(3)];
end
