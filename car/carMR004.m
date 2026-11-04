function car = carMR004(opts)
%CARMR004 The MR004 iteration (4 Nov 2026): MR003 v3 (pedal-box stations, reports/MR003/MR003_layout.mat) as the seed,
% legality and reliability first, then points. Loads the MR004 designed geometry (reports/MR004/MR004_geometry.mat:
% hpFront, hpRear, label) when it exists, else MR003's.
%   car = carMR004()                      car = carMR004(struct('geometry', false))
%   opts.layout   MR003 layout file (default MR003_layout.mat)      opts.boxes   frameCornerBoxes options
%   opts.unsprung false = keep the mass-table unsprung placeholders (default true: mass/unsprungModel.m)
%   opts.frame    false = ignore reports/MR004/MR004_frame.mat (the member optimiser's frame mass change and stiffness)
%   opts.rearDamper 'rail' (default: rear damper eye under the rear upper rail) | 'bridge' (under a rear damper bridge)
%   opts.variant  '' | 'heel' (front lower front-leg pickup behind the pedal box, tied by a heel lateral) | 'bs08' (front
%                 bump steer held at 0.08 deg RMS instead of 0.02) | 'tray' (pass 2: pedal box on floor laterals at the
%                 front-leg post feet, layout MR004tray_layout.mat, bump steer 0.08)
% WHAT CHANGES FROM MR003 (each with its reason):
%  1. pickup tab window [17.1 23] mm (was [16 23]): the Aurora MM-5 head is 7/8 in (R 11.1); 6 mm more for the weld toe /
%     fillet lets the head clear the tube. Upper end 23 = the 25 mm hardware window minus the 2 mm build tolerance.
%  2. front bump steer ranked first and, on both axles, held in the joint polish (rankedTargets frontBumpSteerFirst /
%     holdBumpSteer): MR003 v3's high rack left 0.51-0.73 deg RMS bump steer with roll camber held first.
%  3. rear rocker pivot hung under the REAR UPPER RAIL and the rear damper eye under a REAR DAMPER BRIDGE (a lateral between
%     the engine-mount runs C / D at ENG_LAT_R_Z, behind the engine envelope - CAD macro OPT_REAR_DAMPER_BRIDGE). MR003's
%     rear rocker sat 125 mm and its damper eye 98 mm off any tube: the frame FE (4 Nov) put 250 / 500 N m on the tubes
%     they hang from. Same tab window as the front actuation (16..23 below the tube centreline + radius), the engine
%     envelope and the diff / sprocket as keep-outs (15 mm team clearance), rocker levers <= 100 mm.
%  4. the built-up unsprung model (mass/unsprungModel.m: 13.2 / 14.3 kg per corner) replaces the 12.5 kg placeholders.
%  5. the front lower front-leg pickup (FLFAI) stands on its post at or above the lower FBHS rail (evaluateCornerR
%     lowerMfFloorLine): MR003's hung 40 mm under the rail, a 256 N m torsion on it (frame FE).
%  6. the diff-carrier structure is specified to deliver the chain pull into the rear-post nodes (OPT_DIFF_NODES).
%  7. the front-bay pickup posts run from the lower to the UPPER bulkhead support (OPT_POST_TO_UPPER).
if nargin < 1 || isempty(opts), opts = struct(); end
root = fileparts(fileparts(mfilename('fullpath'))); out = fullfile(root, 'reports', 'MR004');
% the designed geometry carries the variant it was solved for (stage 3 saves it): use it unless the caller sets one
gf0 = fullfile(out, 'MR004_geometry.mat');
if ~isfield(opts, 'variant') && getfield_or(opts, 'geometry', true) && isfile(gf0)
    w0 = whos('-file', gf0); if any(strcmp({w0.name}, 'variant')), G0 = load(gf0, 'variant'); opts.variant = G0.variant; end
end
lay = getfield_or(opts, 'layout', 'MR003_layout.mat');
if strcmp(getfield_or(opts, 'variant', ''), 'tray') && ~isfield(opts, 'layout'), lay = 'MR004tray_layout.mat'; end   % pass 2
BT = buildTolerance(); headR = 0.875 * 25.4 / 2;                    % Aurora MM-5 (5/16 in): 7/8 in head
bo = getfield_or(opts, 'boxes', struct()); if ~isfield(bo, 'tab'), bo.tab = [max(BT.tab(1), headR + 6), BT.tab(2)]; end
lp = getfield_or(opts, 'layoutPath', fullfile(root, 'reports', 'MR003', lay));   % MR005 (4 Nov 2026): any layout file
car = carMR003(struct('geometry', getfield_or(opts, 'geometry', true), 'layout', lay, 'layoutPath', lp, 'boxes', bo));
car.meta.name = 'MR004'; car.meta.iteration = 'MR004';
L = load(lp); S = L.S;
car.design.frontBumpSteerFirst = true; car.design.holdBumpSteer = true;
% variant 'heel' (4 Nov 2026, frame FE dry run): the front lower front-leg pickup BEHIND the pedal box, where a floor
% lateral under the driver's heels can tie the left and right FLFAI nodes (inside the pedal-box footprint no lateral fits,
% so the FLFAI lateral load bent the lower FBHS: ratio 2.1 at 1.25 x 0.083)
car.meta.variant = getfield_or(opts, 'variant', '');
% variant 'bs08': front bump steer held at <= 0.08 deg RMS instead of 0.02 (room for the roll centre / roll camber)
if strcmp(car.meta.variant, 'bs08'), car.design.bumpSteerTolFront = 0.08; end
% variant 'tray' (pass 2, tests/dev/dev_mr004_tray_layout.m): the pedal box on floor laterals at the FLFAI / FUFAI post feet;
% layout MR004tray_layout.mat (pedal envelopes raised onto the tray), front-leg posts held behind S.pedalTray.xMin
if strcmp(car.meta.variant, 'tray')
    car.design.bumpSteerTolFront = 0.08; car.chassis.pedalTray = true;
    if isfield(S, 'pedalTray')
        for b = {'lower_mf', 'upper_mf'}, car.chassis.cornerBoxFront_mm.(b{1})(1, 1) = max(car.chassis.cornerBoxFront_mm.(b{1})(1, 1), S.pedalTray.xMin); end
    end
end
if strcmp(car.meta.variant, 'heel') && isfield(S, 'pedalEnv')
    car.chassis.cornerBoxFront_mm.lower_mf(1, 1) = max(car.chassis.cornerBoxFront_mm.lower_mf(1, 1), S.pedalEnv(1, 2) + 15 + S.tubeR);
end
% FLFAI on its post (item 5): lower front-leg pickup at or above the lower FBHS rail (bulkhead bottom -> Front Hoop base)
car.chassis.lowerMfFloorLineFront_mm = [S.bh.x, S.bh.z0, S.fh.x, S.fh.baseZ];
% ---- rear actuation on tubes (item 3) ----
r = S.tubeR; offA = -(r + fliplr(BT.tab));                           % actuation tabs: the MR003 front window
ur = mean(car.chassis.sisBand_mm);                                   % the rear upper rail starts at the MH upper-SIS node
mhx = @(z) S.mh.x + (z - S.mh.baseZ) * tand(S.mh.lean);
x0 = mhx(ur); railLine = [x0, ur, S.post.x, S.post.zTop];            % rear upper rail M8 -> PT, side view
yRail = @(x) S.mh.y + (S.post.y - S.mh.y) * (x - x0) / (S.post.x - x0);
de = 0; if isfield(L, 'B') && isfield(L.B, 'engine'), de = S.engine.com(1) - L.B.engine.com(1); end
xEC = 1595.5 + de; zEL = 513;                                        % engine lugs C / D and ENG_LAT_R_Z (cad/exportFrameVariables)
bridgeLine = [xEC, zEL, S.post.x, zEL];
dmp = car.setup.damper.envelope;
pivX = [max(x0 + 150, S.engine.box(1, 2) - 150), S.post.x - r - 15];
yHalf = @(x) 75 + (230 - 75) * (x - xEC) / (S.post.x - xEC);         % engine-mount run C / D half-width at X
dX = [S.engine.box(1, 2) + 15 + dmp.bodyR_mm, S.post.x - r - 15];
% rear damper eye (opts.rearDamper): 'rail' (default, 4 Nov 2026) - under the SAME rear upper rail as the rocker, ahead of it,
% in the side plane (a node there is the mount synthesis' job); 'bridge' - under the rear damper bridge. The provisional
% MR004 stage 3 put the bridge eyes 24 mm off the car centreline: two 3-5 kN damper loads mid-way along a 400 mm lateral,
% ~900 N m - no tube carries that, the eye must sit at / near a side-plane node instead.
rdm = getfield_or(opts, 'rearDamper', 'rail');
yLine = [x0, S.mh.y, S.post.x, S.post.y];                            % rear upper rail in plan view
if strcmp(rdm, 'bridge')
    car.chassis.actuationPointZRear_mm = struct('pivot', offA, 'pivotLine', railLine, 'damperChassis', offA, 'damperLine', bridgeLine, ...
        'pivotX', pivX, 'pivotY', [-8 8], 'pivotYLine', yLine, 'damperChassisX', dX, 'damperChassisY', [20, yHalf(dX(1)) - r - 15]);
else
    car.chassis.actuationPointZRear_mm = struct('pivot', offA, 'pivotLine', railLine, 'damperChassis', offA, 'damperLine', railLine, ...
        'pivotX', pivX, 'pivotY', [-8 8], 'pivotYLine', yLine, 'damperChassisX', [x0 + 60, S.post.x - r - 15], 'damperChassisY', [-8 8], 'damperYLine', yLine);
end
odR = getfield_or(S.chain, 'odR', 272);
diffBox = [S.diff.x + [-1 1] * odR / 2; S.diff.y + [-1 1] * S.diff.half; S.diff.z + [-1 1] * odR / 2];
car.chassis.actuationKeepOutRear = struct('rockerLeverMax', 100, 'keepOutClearance', 15, 'keepOutBoxes', {{S.engine.box, diffBox}});
if strcmp(rdm, 'bridge'), car.chassis.rearDamperBridge_mm = struct('x', NaN, 'z', zEL, 'line', bridgeLine, 'runs', [xEC 75; S.post.x 230]); end
% diff carriers (item 6): the carrier structure delivers the chain pull (7.6 kN at the traction peak) into the rear-post
% NODES (base lateral, rear engine lateral) - the frame FE put the MR003 carrier load mid-post (613 MPa on 1 x 0.049)
car.chassis.diffMountToNodes = true;
% front-bay posts (item 7): lower FBHS -> UPPER FBHS (OPT_POST_TO_UPPER), crossing the diagonal - with the rack and the upper
% wishbone raised the front-leg pickups sit above the rev D post tops (MR004 FUFAI Z 365 vs post top 283)
car.chassis.postsToUpperRail = true;
% ---- geometry ----
gf = fullfile(out, 'MR004_geometry.mat');
if getfield_or(opts, 'geometry', true) && isfile(gf)
    G = load(gf); car.geometry.hpFront = G.hpFront; car.geometry.hpRear = G.hpRear;
    car.meta.hardpointSet = getfield_or(G, 'label', 'MR004 designed geometry');
    car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
end
% ---- frame members (stage 3: opt/optimizeFrameMembers on the exported MR004 frame): tube mass change + stiffness ----
ff = fullfile(out, 'MR004_frame.mat');
if getfield_or(opts, 'frame', true) && isfile(ff)
    Fr = load(ff, 'frame'); i = find(contains({car.mass.components.name}, 'Chassis frame'), 1);
    if ~isempty(i), car.mass.components(i).mass_kg = car.mass.components(i).mass_kg + Fr.frame.dMass_kg; end
    car.chassis.torsionalStiffness_NmPerDeg = Fr.frame.K_NmPerDeg; car.meta.frameSet = Fr.frame.label;
    car = carRederiveTotals(car);
end
% ---- unsprung (item 4) ----
if getfield_or(opts, 'unsprung', true), car = applyUnsprungModel(car); end
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
end
