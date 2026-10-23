function [pose, flags] = solveCornerPoseIterative(hp, d, thetaL, rackDisp, guess)
%SOLVECORNERPOSE Solve the double-wishbone + tie-rod/toe-link closed-loop
%   vector equations for a given lower-wishbone rotation angle thetaL (deg,
%   the independent "bump" parameter driving wheel travel) and a rack/toe
%   link displacement rackDisp (mm).
%
%   Method (closed-loop vector analysis, two nested 1-D loop closures):
%     1) Rotate the lower ball joint about the lower wishbone axis by thetaL.
%     2) Solve thetaU (upper wishbone angle) so the kingpin distance
%        |UBJ-LBJ| matches the reference (rigid kingpin/upright) length.
%     3) The upright's orientation is now pinned up to one free spin angle
%        about the current kingpin axis; solve that spin angle so the
%        tie-rod / toe-link length matches its reference length.
%   Both loop closures use robustFzero, which explicitly flags configurations
%   with no physical solution (over-articulation / geometric lock-out).
%
%   guess (optional struct with fields thetaU, thetaSpin) seeds the search
%   near a known-good nearby solution - pass the previous sweep step's pose
%   when sweeping thetaL, so the solver tracks one continuous kinematic
%   branch instead of possibly jumping to a different valid root of the
%   (generally multi-valued) loop-closure equations between adjacent steps.
if nargin < 4
    rackDisp = 0;
end
if nargin < 5 || isempty(guess)
    guess = struct('thetaU', 0, 'thetaSpin', 0);
    scanRange = 60;   % fresh solve: search +-60 deg of the reference angle (the
                      % assembly-mode guard below rejects a flipped root that
                      % still lands inside this window)
else
    scanRange = 20;   % tighter window when continuing from a nearby solution
end
flags = struct('converged', true, 'warnings', {{}});

LBJ = rotatePointAboutAxis(hp.lower.ballJoint0, hp.lower.axisPoint, hp.lower.axisDir, thetaL);

f = @(th) norm(rotatePointAboutAxis(hp.upper.ballJoint0, hp.upper.axisPoint, hp.upper.axisDir, th) - LBJ) - d.kingpinLength0;
[thetaU, residU, convU] = robustFzero(f, guess.thetaU, scanRange);
if ~convU
    flags.converged = false;
    flags.warnings{end+1} = sprintf('Upper wishbone: kingpin length not reachable at thetaL=%.2f deg (over-articulation).', thetaL);
end
UBJ = rotatePointAboutAxis(hp.upper.ballJoint0, hp.upper.axisPoint, hp.upper.axisDir, thetaU);

refAxis = hp.lower.ballJoint0 - hp.upper.ballJoint0;
curAxisRaw = LBJ - UBJ;
kingLen = norm(curAxisRaw);
if kingLen < 1e-6
    flags.converged = false;
    flags.warnings{end+1} = 'Kingpin axis length ~0: singular upright orientation.';
    curAxisN = [0 0 1];
else
    curAxisN = curAxisRaw / kingLen;
end
Rbase = alignVectorsRotationMatrix(refAxis, curAxisN);

% ASSEMBLY-MODE GUARD (2026-09-24, independent review R2-S1): the kingpin
% equation has a second root with the upright flipped or folded over (e.g.
% the lower ball joint ABOVE the upper one), which a fresh solve at large
% thetaL can land on inside the scan window. A physical pose keeps the
% kingpin within 60 deg of its reference direction.
kingpinTiltDeg = acosd(max(min(dot(refAxis / norm(refAxis), curAxisN), 1), -1));
if kingpinTiltDeg > 60
    flags.converged = false;
    flags.warnings{end+1} = sprintf(['Kingpin axis tilted %.0f deg from its reference at thetaL=%.2f deg ', ...
        '(flipped/over-rotated assembly branch) - not a physical pose of this linkage.'], kingpinTiltDeg, thetaL);
end

TRI_cur = hp.tie.inner0 + rackDisp * hp.tie.rackAxisDir;
g = @(th) norm(uprightTransformPoint(hp.tie.outer0, hp.upper.ballJoint0, UBJ, Rbase, curAxisN, th) - TRI_cur) - d.tieRodLength0;
[thetaSpin, residSpin, convSpin] = robustFzero(g, guess.thetaSpin, scanRange);
if ~convSpin
    flags.converged = false;
    flags.warnings{end+1} = sprintf('Tie rod/toe link: length not reachable at thetaL=%.2f deg, rack=%.2f mm.', thetaL, rackDisp);
end

TRO = uprightTransformPoint(hp.tie.outer0, hp.upper.ballJoint0, UBJ, Rbase, curAxisN, thetaSpin);
wheelCenter = uprightTransformPoint(hp.wheel.center0, hp.upper.ballJoint0, UBJ, Rbase, curAxisN, thetaSpin);

% reference spin axis for SAE static camber c (negative = top inboard) on
% THIS side: the left wheel's axis points +Y (outboard), so top-inboard
% tilts it UP at the outboard end: [0, cos c, -sin c]; the mirrored right
% corner uses the same +Y-pointing axis, for which top-inboard is
% [0, cos c, +sin c]. FIX 2026-09-24 (independent review R3-S1): both sides
% used [0, cos c, sin c], so c = -1.5 reported +1.5 (top OUTBOARD) on the
% left -- latent while the placeholder static camber is 0.
sLR = 1 - 2 * strcmpi(hp.side, 'R');      % +1 left, -1 right
spinAxis0 = [0, cosd(hp.wheel.staticCamber0), -sLR * sind(hp.wheel.staticCamber0)];
spinAxisCur = uprightTransformDir(spinAxis0, Rbase, curAxisN, thetaSpin);

pose = struct();
pose.thetaL = thetaL; pose.thetaU = thetaU; pose.thetaSpin = thetaSpin; pose.rackDisp = rackDisp;
pose.UBJ = UBJ; pose.LBJ = LBJ; pose.TRO = TRO; pose.TRI = TRI_cur;
pose.wheelCenter = wheelCenter; pose.spinAxis = spinAxisCur;
pose.kingpinDir = curAxisN; pose.Rbase = Rbase;
pose.residuals = struct('kingpin', residU, 'tieRod', residSpin);
end
