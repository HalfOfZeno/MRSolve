function B = frameBaseMR002E()
%FRAMEBASEMR002E The CAD-validated MR002E layout (2 Nov 2026) that the MR003
% frame-station model (chassis/frameStations.m) moves. Every geometric number
% is from MR002E_variables.txt (the SolidWorks equation file of the MR002E
% reference part, Percy v2 driver fit); the masses are the MR002E CAD rows
% (reports/MR002_revD, tests/dev/dev_mr002_revD_mass.m).
% Frame: origin front-axle centre on the ground, X rearward, Y left, Z up, mm.
%
% Why a base layout and not a from-nothing packager: the driver posture, the
% hoop shapes, the harness bar and the head restraint were drawn and checked
% in CAD (helmet clearance 55.0 mm, shoulder belt 2.9 deg, wheel 3.3 mm behind
% the Front Hoop). MR003 keeps those RELATIONSHIPS and moves the blocks
% (cockpit, main hoop, engine, rear axle, differential) as rigid groups, so
% every station the optimizer proposes is one the CAD has already shown can
% be drawn - and the rule layer (rules/checkFrameRules.m) re-proves each
% relationship numerically for every candidate.
B.name = 'MR002E (rev D, variant b) CAD layout';
B.L0 = 1550;                         % wheelbase, mm
B.tubeOD = 31.75; B.tubeR = 15.875;   % 17 Nov 2026 (user: the 1¼" family, SSOT C1): hoops / SIS 31.75 OD. Was 25.4 / 12.7
     % hoop / rail tube for clearance maths (FH, MH are 25 x 2.5: R 12.5 ~ 12.7)
B.bh   = struct('x', -300, 'y', 190, 'z0', 174.0, 'z1', 493.3);   % 17 Nov 2026 (MR003 freeze, L04B): bottom 178.3 -> 174.0 closes the
     % heel row (>= 0 + 2) at the worst front-hoop X of the corner window (146.7): the lower FBHS pivots about the FH base, so
     % the line under the heel (X -90) moves only 0.33 mm per mm of bulkhead drop (heel 0.61 -> 2.03; no other station row moves)   % 17 Nov: bottom -5 for the heel clearance (>= 2 with tolerance) with the 15.875 lower FBHS              % front bulkhead (Size B)
B.fh   = struct('x', 416, 'y', 191.5 + 3.175, 'baseZ', 82.7, 'topZ', 704, 'r', 150, 'braceZ', 672.5);   % 17 Nov: cockpit +3.175/side for the 31.75 USIS (T 4.1.1); brace node +2.5 for T 3.12.2 with the 15.875 hoop
B.mh   = struct('x', 1238.9, 'y', 255, 'baseZ', 82.7, 'zTaper', 660, 'yBend', 171.7, ...
                'zBend', 1193.1, 'r', 150, 'braceZ', 1178.9, 'lean', 8.5);
B.post = struct('dx', 170, 'y', 255, 'zTop', 722.9);                         % rear post X = L + dx
B.sisLoZ = 82.7;                     % lower SIS centreline Z
B.harnessZ = 660;                    % shoulder-harness bar Z (Size A, at the MH taper)
B.harnessR = 31.75 / 2;              % 16 Nov 2026: the bar is an A* tube (1.250 x 0.083, member logic r1) - its own radius in the engine clearance
% Percy v2 (F.5.6.5 95th-percentile template) in the side plane, [X Z]
B.driver = struct('hip', [864 220], 'sh', [1101.6 648.5], 'head', [1150.2 924.3], 'headR', 150, ...
                  'knee', [437.4 392], 'foot', [52.8 139.5], 'toe', [-56.9 306.7]);
B.sw = struct('top', [444.3 698.1], 'bot', [487.7 451.9], 'rimR', 12.7);    % steering wheel rim (side view)
B.hrPadT = 38;                       % head-restraint pad, T.2.8.7.b minimum
% CBR600RR envelope and output sprocket, and the Drexler diff
% 16 Nov 2026: the MR002E SolidWorks skeleton is +Y RIGHT (MR002F plan; intake / exhaust and member-logic chats); MRSolve is
% Y LEFT, so the CAD's asymmetric values are mirrored: the output sprocket / chain is on the car's LEFT (+115.8, the CBR's
% left-side chain) and the diff body centre on the right (-25.6). Everything symmetric is unchanged.
B.engine = struct('com', [1385 0 270], 'box', [1141 1629; -230 230; 81 640], 'spr', [1527 115.8 360]);
B.diff = struct('x', 1712, 'y', -25.6, 'z', 255.8, 'half', 150);
B.rearWheelY = 605;                  % rear wheel centre |Y| (track 1210)
B.clear_mm = 15;                     % part-to-tube clearance the MR002 CAD iteration set (tests/dev/dev_mr002_design.m)
% chain: 520 pitch, 13 / 52 (final drive 4.00, ledger)
B.chain = struct('pitch', 15.875, 'zF', 13, 'zR', 52);
% frame: 67 straight members, 29.7 kg tubes + allowance = 32.8 kg CAD row
B.frame = struct('mass', 32.8, 'cgX', 841, 'cgZ', 384, 'x0', -300, 'x1', 1720, 'K', 2302);
% CAD-informed mass rows (MR002E): name prefix in car.mass.components -> [kg x z]
B.cadRows = {'Chassis frame', 32.8, 841, 384; 'Driver', 75, 813, 444; ...
             'Engine + gearbox', 58, 1385, 270; 'Differential', 8, 1712, 255.8};
end
