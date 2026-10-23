function tbl = cane_creek_dbb225_springs()
%CANE_CREEK_DBB225_SPRINGS Real part-number/spring-rate table for the
% Cane Creek DBB2.25 coilover spring family (2.25" travel), as used with
% the team's Ohlins TTX25 MkII dampers.
%
% Source: Cane Creek Cycling Components, Inc. drawing "Spring 2.25"
% Travel", part no. "See Table", Rev A (production release 10/11/2005),
% supplied by the team 2026-09-22. Transcribed verbatim -- this is real
% hardware data, not a placeholder.
%
%   tbl = cane_creek_dbb225_springs()
%
%   tbl.part_no        : {11x1} cell, e.g. 'DBB2.25/250'
%   tbl.rate_lbin       : 11x1, spring rate [lb/in]
%   tbl.rate_Nm         : 11x1, spring rate [N/m]  (1 lb/in = 175.1268 N/m)
%   tbl.rate_kgmm       : 11x1, spring rate [kg/mm], as printed on the drawing
%   tbl.free_length_mm  : 11x1, free length [mm] (tolerance +/-1.5 mm)
%   tbl.material        : 'SRS60 Steel' for all parts
%   tbl.od_mm           : coil OD, 36.30 (+0.50/-0.00) mm, all parts
%   tbl.rate_tolerance  : +/-5% (per drawing note 4)
%
% Use with sim/roll_stiffness_from_springs.m: pick the front and rear
% spring rate (by part number or lb/in) actually fitted to the car, along
% with the installation/motion ratio at each corner (from the suspension-
% kinematics project, FSAE_Suspension_Sim, once its hardpoints are real),
% to compute a real front/rear roll-stiffness split instead of the
% neutral p.LLTD_front = 0.50 placeholder in vehicle_params_default.m.
%
% NOTE: this spring table alone is not enough to compute LLTD_front --
% you also need the motion ratio at each corner and (if fitted) the
% anti-roll-bar stiffness. See roll_stiffness_from_springs.m's header.
%
% The Ohlins TTX25 MkII damper (as-delivered valving C12/R12, 4-way
% adjustable LSC/HSC/LSR/HSR) that houses these springs has NO separate
% parameter here: this is a quasi-steady-state lap-time simulator with no
% transient suspension dynamics, so a damper force-vs-velocity curve has
% no point of entry into this codebase's physics. That data is directly
% relevant to the team's OTHER MATLAB project, FSAE_Suspension_Sim (see
% that project's status doc) -- see the note added there for what to do
% with it.

tbl = struct();
tbl.part_no = { ...
    'DBB2.25/250'; 'DBB2.25/300'; 'DBB2.25/350'; 'DBB2.25/400'; ...
    'DBB2.25/450'; 'DBB2.25/500'; 'DBB2.25/550'; 'DBB2.25/600'; ...
    'DBB2.25/650'; 'DBB2.25/700'; 'DBB2.25/750' };

tbl.rate_lbin = [250; 300; 350; 400; 450; 500; 550; 600; 650; 700; 750];
tbl.rate_kgmm = [4.46; 5.36; 6.25; 7.14; 8.04; 8.93; 9.82; 10.71; 11.61; 12.50; 13.39];
tbl.free_length_mm = [122; 122; 123; 124; 125; 125; 126; 130; 134; 136; 140];

lbin_to_Nm = 175.1268; % 1 lbf/in = 175.1268 N/m
tbl.rate_Nm = tbl.rate_lbin * lbin_to_Nm;

tbl.material = 'SRS60 Steel';
tbl.finish = 'Black Enamel';
tbl.od_mm = 36.30; % +0.50/-0.00 mm, all part numbers
tbl.rate_tolerance_pct = 5; % +/-5%, drawing note 4
tbl.travel_in = 2.25;

end
