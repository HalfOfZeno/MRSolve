function [pt2, dir2, degenerate] = swingArmLine2D(axisPoint, axisDir, ballJoint0, viewDims, station)
%SWINGARMLINE2D Front-/side-view "swing arm" line for a wishbone rotating
%   about a fixed 3-D axis. Two constructions:
%
%   [pt2, dir2, deg] = swingArmLine2D(axisPoint, axisDir, ballJoint, viewDims)
%     The projected-velocity line: through the ball joint's projection,
%     normal to the ball joint's velocity projected into the view. Exact
%     for a pivot axis perpendicular to the view (the classical graphical
%     line from the ball joint through the pivot); for an INCLINED axis an
%     approximation (the out-of-view velocity component is ignored).
%
%   [pt2, dir2, deg] = swingArmLine2D(axisPoint, axisDir, ballJoint, viewDims, station)
%     (14 Oct 2026) The rigorous 3-D construction: the upright's instant
%     axis is the intersection LINE of the two wishbone planes (each the
%     plane through its pivot axis and its ball joint; Milliken RCVD ch.
%     17), and the 2-D instant centre of a view is where that line pierces
%     the view plane through `station` (the contact patch / wheel centre,
%     1x3). This returns the ARM PLANE's trace in that view plane, so the
%     two traces meet exactly at the piercing point. Same direction as the
%     velocity line (the ball joint moves normal to its arm plane); the
%     point differs by the plane's rise between the ball joint and the
%     station, which is zero for an axis perpendicular to the view and 1-2
%     mm of roll-centre height on the v6 front (upper axis tilted 2.7 deg).
%     The ranked optimizer's cornerMetricsR uses this construction, so with
%     `station` both report the same roll-centre heights and anti-geometry.
%
%   viewDims selects the two global axes kept for the 2-D view, e.g.
%   [2 3] for the front view (Y,Z) or [1 3] for the side view (X,Z).
v = cross(axisDir(:)', ballJoint0(:)' - axisPoint(:)');     % arm-plane normal = ball-joint velocity direction
v2 = v(viewDims);
pt2 = ballJoint0(viewDims);
if norm(v2) < 1e-9
    degenerate = true;   % ball-joint velocity has no component in this view / plane parallel to the view
    dir2 = [1 0];
    return
end
degenerate = false;
dir2 = [-v2(2), v2(1)];   % perpendicular to the projected velocity = along the plane's trace
if nargin > 4 && ~isempty(station)
    k = setdiff(1:3, viewDims);                               % the depth direction of the view
    rise = v(k) * (station(k) - ballJoint0(k));               % n . (station - BJ) along the depth
    pt2 = pt2 - v2 * rise / (v2 * v2');                       % slide the point so the trace sits in the station's plane
end
end
