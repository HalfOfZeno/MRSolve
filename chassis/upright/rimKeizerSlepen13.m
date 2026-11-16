function W = rimKeizerSlepen13(innerBC_in, outerBC_in, centre)
%RIMKEIZERSLEPEN13 The Keizer 13" FSAE "Slepen" modular wheel as geometry the upright / hub / brake design can use
% (16 Nov 2026; user: "these are most likely the rims"; CAD + dimension sheets supplied by the user the same day, measured
% here - see the SOURCES block). Axial coordinate a: along the wheel axis, OUTBOARD positive, origin at the TYRE
% CENTRELINE (the wheel centre plane, WCP: midway between the two bead-flange inner faces); r: radius from the axis. mm.
%
%   W = rimKeizerSlepen13(innerBC_in, outerBC_in)            0.5" drop centre (the one with CAD)
%   W = rimKeizerSlepen13(innerBC_in, outerBC_in, centre)    centre 'drop05' (default) | 'flat' | 'drop10'
%   innerBC_in  inner half 3..9 (Keizer "13xN inBC"), outerBC_in outer half 1..9 (13x1.5 exists)
%
%   W.ET_mm          hub mounting face (centre pad, inboard face) relative to the WCP: + = outboard of the tyre centreline
%   W.mate_mm        inner half's mating face (the centre ring's inboard face) relative to the WCP
%   W.width_mm       flange-to-flange (bead seat) width; W.innerFlange_mm / W.outerFlange_mm their inner faces
%   W.innerEdge_mm   the inner half's car-side edge
%   W.barrel         inner-half inner surface as [a r] rows from the mating face to the inner edge (the brake / upright
%                    envelope: everything that turns with the hub and everything fixed to the upright stays inside it)
%   W.flange         mating flange: r [114.3 131.0], a [mate - 3.175, mate]; 15 x 5/16" bolts on r 123.75 (heads / nuts
%                    stand ~8 mm proud: ASSUMED, the sheets give no fastener)
%   W.hub            4 x 100 mm lug circle, 1/2" (12.7) holes, 60 deg conical seats (lug NUTS on 1/2"-20 or M12 studs),
%                    centre bore 56.0 (2.205"), pad 13.0 thick at the bore
%   W.centre         name, dropFromRing_mm (hub face to the ring's inboard face), ring thickness 7.5, verified (CAD?)
%
% SOURCES (all measured 16 Nov 2026 from the user's files, cad/parts/keizer_13_fsae_slepen):
%   inner halves 13x3..13x9 inBC STEP (inch): mating flange ID 9.000 (r 114.30), wall 0.125, bolt PCD 9.744 (15 x .313),
%     flange-to-barrel cone (z, r) (-0.125, 5.155) (-0.227, 5.566) (-0.526, 6.127) (-0.747, 6.260) in, barrel ID 12.520
%     ('BRAKE CLEARANCE' on the sheet, r 159.0) to z = -(BC - 1.721), bead seat ID 6.26 -> 6.363 to -(BC - 0.270), flange
%     lip (ID >= 13.35) to the edge at -(BC + 0.278); outer halves: bead seat to +(BC - 0.280)
%   Slepen Center 4x100 0.50" Drop (KA_01_40_5, 3.27 lb; STEP / STL, mm): pad face at z 0, ring z 20.625..28.125
%     ('20.62 .812' and '7.5 .295' on the sheet), spokes dish to 39.36 ('1.550 TYP THICKNESS'), bore 2.205, lugs Ø .500
%     on 3.937 with 60 deg seats, OD 10.484
%   'flat' / 'drop10': NOT VERIFIED. The 'Flat' sheet + IGES on keizerwheels.com are an old KA-40-3 8x100 blank and the
%     '1 Drop' sheet a 2014 KA-40-3 universal; both taken as the 0.5" drop -/+ 12.7 mm (drop to ring 7.9 / 33.3 mm).
if nargin < 3 || isempty(centre), centre = 'drop05'; end
in = 25.4;
switch lower(centre)
    case 'drop05', drop = 20.625; ver = true;
    case 'flat',   drop = 20.625 - 12.7; ver = false;
    case 'drop10', drop = 20.625 + 12.7; ver = false;
    otherwise, error('rimKeizerSlepen13:centre', 'centre must be ''drop05'', ''flat'' or ''drop10''.');
end
ring = 7.5;
% wheel-local z (outboard +) from the hub face: ring [drop, drop + ring]; inner half hangs inboard of z = drop
zIF = drop - in * (innerBC_in - 0.270);                % inner bead-flange inner face
zOF = drop + ring + in * (outerBC_in - 0.280);        % outer bead-flange inner face
zW = (zIF + zOF) / 2;                                 % tyre centreline
W.innerBC_in = innerBC_in; W.outerBC_in = outerBC_in;
W.ET_mm = -zW;
W.mate_mm = drop - zW;
W.width_mm = zOF - zIF; W.innerFlange_mm = zIF - zW; W.outerFlange_mm = zOF - zW;
W.innerEdge_mm = drop - in * (innerBC_in + 0.278) - zW;
cone = [-0.125 5.155; -0.227 5.566; -0.526 6.127; -0.747 6.260];      % in, from the mating face
bar = [cone; -(innerBC_in - 1.721) 6.260; -(innerBC_in - 1.721) 6.285; -(innerBC_in - 0.849) 6.308; ...
       -(innerBC_in - 0.598) 6.352; -(innerBC_in - 0.270) 6.363; -(innerBC_in - 0.270) 6.677; -(innerBC_in + 0.278) 6.677];
W.barrel = [W.mate_mm + in * bar(:, 1), in * bar(:, 2)];
W.flange = struct('r', in * [4.500 5.155], 'a', W.mate_mm + [-in * 0.125, 0], 'boltPCD', in * 9.744, 'nBolts', 15, ...
    'boltHole', in * 0.313, 'fastenerStandOut_mm', 8, 'note', '5/16" rim bolts, head / nut stand-out ASSUMED 8 mm');
W.hub = struct('nLugs', 4, 'pcd', 100, 'lugHole', in * 0.500, 'seat', '60 deg cone (lug nuts)', 'bore', in * 2.205, ...
    'padThickness', 13.0, 'faceA_mm', W.ET_mm);
W.centre = struct('name', centre, 'dropFromRing_mm', drop, 'ringThickness_mm', ring, 'verified', ver, 'mass_lb', 3.27);
W.barrelMinR_mm = in * 6.260;
end
