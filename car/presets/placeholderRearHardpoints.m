function hp = placeholderRearHardpoints()
%PLACEHOLDERREARHARDPOINTS The original 2026-09 placeholder rear corner kept as a TEST FIXTURE. Was config/rearHardpoints.m. Rear-left corner hardpoints for the FSAE double wishbone.
%   Values sourced from the project CAD equations export (equations.txt)
%   where available. See ASSUMPTIONS.md. Coordinate system: X rearward+,
%   Y outboard+ (this side), Z up+. Units: mm, degrees.

hp = struct();
hp.side   = 'L';
hp.corner = 'rear';

% ---- Upper wishbone -----------------------------------------------------
% Ball joint - SOURCE: RUBJO_X/Y/Z
hp.upper.ballJoint0 = [1530, 490, 310];
% Inboard pivot axis - SOURCE: RUFAI_X (X), RUCAI_Y (Y), RUCAI_Z (Z).
% ASSUMED-2: axis direction parallel to vehicle X (only one inboard
% reference point given, same pattern as the front upper wishbone).
hp.upper.axisPoint  = [1410, 260, 278];
hp.upper.axisDir    = [1, 0, 0];
hp.upper.legSpread  = 70;   % mm, ASSUMED-2 - leg positions for drawings and the packaging
                            %   screen only (the kinematics use the pivot AXIS alone)

% ---- Lower wishbone -------------------------------------------------------
% Ball joint - SOURCE: RLBJO_X/Y; Z shared with axis Z via RL_Z (CONFIRMED).
hp.lower.ballJoint0 = [1530, 510, 120];
% Inboard pivot axis - BOTH physical pivots given explicitly here (no
% assumption needed): RLFAI_X = 1380, RLRAI_X = 1680, sharing RLCAI_Y = 240
% and RL_Z = 120.
hp.lower.axisPoint  = [1380, 240, 120];   % axis reference point = front leg
hp.lower.axisDir    = [1, 0, 0];
hp.lower.legSpread  = 1680 - 1380;        % REAL value (not assumed)
hp.lower.legPoints  = [1380, 240, 120; 1680, 240, 120];   % both REAL pivots (front; rear) - used by
                                          % the packaging screen and drawings (core/wishboneLegPoints.m)

% ---- Toe link (rear "tie rod") ---------------------------------------------
% SOURCE: RTL_X and RTL_Z shared explicitly by both ends (CONFIRMED, not
% assumed), RTLO_Y, RTLI_Y.
hp.tie.outer0      = [1630, 500, 160];
hp.tie.inner0      = [1630, 250, 160];
hp.tie.rackAxisDir = [0, 1, 0];   % rear toe link is normally fixed-length,
                                  % not rack-actuated; rackDisp should be
                                  % left at 0 for this corner in the sweep.

% ---- Wheel / tyre (NOT in source data - PLACEHOLDER) -----------------------
hp.wheel.center0       = [1560, 590, 228.6];  % PLACEHOLDER - update from CAD
hp.wheel.staticRadius  = 228.6;               % PLACEHOLDER, mm
hp.wheel.width         = 190;                 % PLACEHOLDER, mm
hp.wheel.staticCamber0 = 0;                   % PLACEHOLDER, deg
hp.wheel.rimRadius     = 127;                % PLACEHOLDER, mm (~10in wheel bead radius; anything
                                              %   radially inside this is normal hub/upright/brake
                                              %   territory for the packaging-clearance check, not
                                              %   a tyre-interference concern - see
                                              %   metrics/computePackagingClearance.m)

% ---- Pushrod (NOT in source data - PLACEHOLDER) ----------------------------
hp.pushrod.attachedTo   = 'lower';            % 'lower' | 'upper' | 'upright'
hp.pushrod.inboardOnArm = [1470, 460, 150];   % PLACEHOLDER point, rigid on lower wishbone

% ---- Bellcrank (chassis-mounted, NOT in source data - PLACEHOLDER) --------
% Geometry chosen the same way as the front corner (see ASSUMPTIONS.md /
% MATLAB session log) so the pushrod loop stays solvable across most of the
% +-25 deg thetaL demo sweep. Still fictitious: replace with real CAD values.
hp.bellcrank.pivot            = [1600.00, 420.00, 360.00];
hp.bellcrank.axisDir          = [1, 0, 0];
hp.bellcrank.pushrodArmPoint0 = [1620.58, 507.13, 350.80];
hp.bellcrank.damperArmPoint0  = [1620.58, 395.81, 275.79];

% ---- Damper -----------------------------------------------------------------
hp.damper.chassisPoint = [1600.00, 300.00, 520.00];

% ---- Driveshaft / half-shaft (NOT in source data - PLACEHOLDER, RWD only) -
% Inboard CV joint location at the differential output. Used only by
% metrics/computeHalfShaftAngle.m (Feature 6, half-shaft articulation
% check) - irrelevant for a front corner (not driven) or a car with a
% solid axle instead of independent driveshafts.
hp.driveshaft.inboardPoint = [1530, 60, 120];   % PLACEHOLDER - update from diff CAD

% ---- Elastokinematic compliance (SCAFFOLD ONLY, all zero = rigid) --------
hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
