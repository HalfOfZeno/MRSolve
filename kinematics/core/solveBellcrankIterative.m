function [thetaBc, damperLength, converged, warnMsg] = solveBellcrankIterative(hp, d, pushrodInboardPt, thetaBcGuess)
%SOLVEBELLCRANK Solve the bellcrank rotation angle (about its fixed chassis
%   axis) from the pushrod length constraint, then compute the resulting
%   damper length. Second closed loop of the actuation system, solved the
%   same way (rigid rotation about a fixed axis + robustFzero) as the
%   wishbones.
%
%   thetaBcGuess (optional) seeds the search near a known-good nearby
%   solution - pass the previous sweep step's thetaBc to track one
%   continuous branch across a sweep (see solveCornerPose).
if nargin < 4 || isempty(thetaBcGuess)
    thetaBcGuess = 0;
    scanRange = 60;   % fresh solve: roots beyond +-60 deg of the reference angle are
                      % other (flipped-assembly) branches of the loop equation, not
                      % physical poses of this linkage
else
    scanRange = 20;
end
f = @(th) norm(rotatePointAboutAxis(hp.bellcrank.pushrodArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, th) - pushrodInboardPt) - d.pushrodLength0;
[thetaBc, ~, converged] = robustFzero(f, thetaBcGuess, scanRange);
warnMsg = '';
if ~converged
    warnMsg = 'Bellcrank: pushrod length not reachable at this travel (over-articulation / geometric lock-out).';
end
damperArmCur = rotatePointAboutAxis(hp.bellcrank.damperArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
damperLength = norm(damperArmCur - hp.damper.chassisPoint);
end
