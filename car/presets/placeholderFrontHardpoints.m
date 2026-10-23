function hp = placeholderFrontHardpoints()
%PLACEHOLDERFRONTHARDPOINTS The original 2026-09 placeholder front corner (1520 mm wheelbase, damper extends in bump) kept as a TEST FIXTURE. Was config/frontHardpoints.m. Front-left corner hardpoints for the FSAE double wishbone.
%   Values sourced from the project CAD equations export (equations.txt)
%   where available. See ASSUMPTIONS.md for the full justification of every
%   inference/placeholder. Coordinate system: X rearward+, Y outboard+ (this
%   side), Z up+. Units: mm, degrees.

hp = struct();
hp.side   = 'L';
hp.corner = 'front';

% ---- Upper wishbone -----------------------------------------------------
% Ball joint (outer, moving) - SOURCE: FUBJO_X/Y/Z
hp.upper.ballJoint0 = [15, 520, 310];
% Inboard pivot axis - SOURCE: FUCAI_X/Y/Z (single reference point).
% ASSUMED-2: axis direction taken parallel to vehicle X; only the axis Y,Z
% matter to the solver (see ASSUMPTIONS.md).
hp.upper.axisPoint  = [120, 280, 285];
hp.upper.axisDir    = [1, 0, 0];
hp.upper.legSpread  = 70;   % mm, ASSUMED-2 - leg positions for drawings and the packaging
                            %   screen only (the kinematics use the pivot AXIS alone)

% ---- Lower wishbone -------------------------------------------------------
% Ball joint - SOURCE: FLBJO_X/Y; Z shared with axis Z via FL_Z (CONFIRMED,
% see ASSUMPTIONS.md - the CAD file reuses FL_Z for both dimensions).
hp.lower.ballJoint0 = [10, 540, 120];
% Inboard pivot axis - SOURCE: FLCAI_X (X), FLFAI_Y = FLRAI_Y = 250 (Y),
% FL_Z = 120 (Z).
hp.lower.axisPoint  = [150, 250, 120];
hp.lower.axisDir    = [1, 0, 0];
hp.lower.legSpread  = 70;   % mm, ASSUMED-2 - leg positions for drawings and the packaging
                            %   screen only (the kinematics use the pivot AXIS alone)

% ---- Tie rod (front steering link) ----------------------------------------
% SOURCE: TR_X (shared X, ASSUMED-3 for the inner point), TRO_Y/Z, TRI_Y/Z.
hp.tie.outer0     = [80, 521.77, 270];
hp.tie.inner0     = [80, 277.27, 293.19];
hp.tie.rackAxisDir = [0, 1, 0];   % ASSUMED: rack travel purely lateral

% ---- Wheel / tyre (NOT in source data - PLACEHOLDER) -----------------------
hp.wheel.center0       = [40, 600, 228.6];  % PLACEHOLDER - update from CAD
hp.wheel.staticRadius  = 228.6;             % PLACEHOLDER (~9 in loaded radius), mm
hp.wheel.width         = 190;               % PLACEHOLDER, mm
hp.wheel.staticCamber0 = 0;                 % PLACEHOLDER, deg (reference-pose camber)
hp.wheel.rimRadius     = 127;                % PLACEHOLDER, mm (~10in wheel bead radius; anything
                                              %   radially inside this is normal hub/upright/brake
                                              %   territory for the packaging-clearance check, not
                                              %   a tyre-interference concern - see
                                              %   metrics/computePackagingClearance.m)

% ---- Pushrod (NOT in source data - PLACEHOLDER) ----------------------------
% Attached to the lower wishbone near the ball joint (common FSAE practice).
hp.pushrod.attachedTo   = 'lower';          % 'lower' | 'upper' | 'upright'
hp.pushrod.inboardOnArm = [45, 470, 150];   % PLACEHOLDER point, rigid on lower wishbone

% ---- Bellcrank (chassis-mounted, NOT in source data - PLACEHOLDER) --------
% Geometry chosen (see tests / MATLAB session log) so the pushrod loop stays
% solvable across most of the +-25 deg thetaL demo sweep, only locking out
% at the extreme ends - a more representative placeholder than an arbitrary
% guess. Still fictitious: replace with real CAD values.
hp.bellcrank.pivot            = [160.00, 430.00, 360.00];
hp.bellcrank.axisDir          = [1, 0, 0];
hp.bellcrank.pushrodArmPoint0 = [183.54, 516.23, 349.50];
hp.bellcrank.damperArmPoint0  = [183.54, 404.69, 276.90];

% ---- Damper -----------------------------------------------------------------
hp.damper.chassisPoint = [160.00, 300.00, 520.00];   % PLACEHOLDER chassis mount

% ---- Elastokinematic compliance (SCAFFOLD ONLY, all zero = rigid) --------
hp.compliance.toePerFy    = 0;   % deg / N, PLACEHOLDER
hp.compliance.camberPerFy = 0;   % deg / N, PLACEHOLDER
hp.compliance.toePerMz    = 0;   % deg / (N*mm), PLACEHOLDER
end
