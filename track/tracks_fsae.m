function tracks = tracks_fsae(ds_mesh, veh, transition_m)
%TRACKS_FSAE Track models for the four FSAE Dynamic Events that have a
% track geometry (Efficiency reuses the Endurance track/laps).
%
%   tracks = tracks_fsae()               % default mesh 1.0 m, default car
%   tracks = tracks_fsae(ds_mesh)        % Autocross/Endurance use min(ds_mesh, 0.5 m)
%   tracks = tracks_fsae(ds_mesh, veh)   % skidpad path sized for THIS car
%
% Rule geometry used (FSAE Rules 2027 V1.0, Google Drive: FSAE -> 01 Rules
% & Compliance):
%   Acceleration (D.9)  : 75 m from starting line to finish line (D.9.1.1),
%                          car staged with its foremost part 0.30 m behind
%                          the starting line, timing starts when it crosses
%                          that line (D.9.2.3.a/c). Modelled as a 75.30 m
%                          standing-start straight with
%                          tracks.accel.timing_start_s = 0.30 -- lap_sim.m
%                          times only the last 75 m. FIX 2026-09-24 (solver
%                          code review L5): the old 75 m run from rest was
%                          ~0.21 s (5%) slow, because the car actually
%                          crosses the timing line at ~2.7 m/s. Mesh is
%                          0.1 m (0.5 m added ~0.02 s of discretisation
%                          error on a ~3.7 s run).
%   Skidpad (D.10)      : figure-eight of two tangent circles, inner dia
%                          15.25 m, outer dia 21.25 m, 3.0 m wide path
%                          (D.10.1.1). Modelled as one steady-state
%                          constant-radius circle (Right = Left by symmetry
%                          in a point-mass model) at the radius a driver
%                          actually drives: hugging the inner circle, so
%                          CG path R = 7.625 m + half the car's overall
%                          width + a 0.05 m margin (8.35 m for the default
%                          car). FIX 2026-09-24 (L7): the lane centreline
%                          (9.125 m) overstated the time by ~5%.
%   Autocross (D.11)    : a standing-start run (D.11.2.3: staged behind the
%                          line, timed from it) -- an OPEN track with
%                          timing_start_s, like Accel (placeholder staging
%                          3.0 m; the organisers set it per event).
%                          tracks.autocross_loop is the same layout as a
%                          closed flying lap. No fixed layout is published;
%                          `autocross_example` is an ILLUSTRATIVE ~0.83 km
%                          layout inside the D.11.1.1 envelope (straights
%                          <= 60/45 m, constant turns 23-45 m dia, hairpins
%                          >= 9 m OD, min width 3.5 m, ~0.80 km, average
%                          speed 40-48 km/h). Its "slalom" groups are tight
%                          S-bends (+-80..160 deg arcs), not straight-line
%                          cone slaloms at D.11.1.1.e's 7.62-12.19 m
%                          spacing. Replace it with a digitised real course
%                          (build_track.m / import_gps_track.m).
%   Endurance (D.12)    : closed flying laps (the single standing start of a
%                          ~22 km run is not modelled: ~0.5 s, ~0.03%).
%                          `endurance_example` is one ILLUSTRATIVE ~0.99 km
%                          lap inside the D.12.2.2 envelope (straights
%                          <= 77/61 m, constant turns 30-54 m dia, hairpins
%                          >= 9 m OD, min width 4.5 m) and aimed at its
%                          explicit target "Average speed should be 48
%                          km/hr to 57 km/hr with top speeds of
%                          approximately 105 km/hr". The number of laps for
%                          the ~22 km distance (D.12.2.1) comes from
%                          endurance_laps_for_distance() on the ACTUAL
%                          built length.
%   Both closed layouts close in distance/curvature only, not in the plane
%   (track.closure_gap_m): lap times are right, x/y plots show a gap. main_
%   FSAE_LTS.m prints each event's simulated average speed against the
%   rule's target band. (History: both layouts were tightened on
%   2026-09-24 from much more open versions that ran 68 / 76 km/h.)

if nargin < 1 || isempty(ds_mesh), ds_mesh = 1.0; end
if nargin < 2 || isempty(veh), veh = vehicle_params_default(); end

tracks = struct();

%% Acceleration: D.9.1.1 75 m course + D.9.2.3 0.30 m staging, standing start
staging_m = 0.30;                                  % D.9.2.3.a
tracks.accel = build_track({ {'straight', 75 + staging_m} }, min(ds_mesh, 0.1), false);
tracks.accel.timing_start_s = staging_m;           % D.9.2.3.c: timing starts at the line

%% Skidpad: D.10.1.1, inner circle 15.25 m dia, driven hugging the inner cones
R_inner = 15.25 / 2;
skid_margin_m = 0.05;                              % clearance to the inner cones (placeholder)
R_skidpad = R_inner + veh.overall_width_m / 2 + skid_margin_m;
R_skidpad = min(R_skidpad, 21.25/2 - veh.overall_width_m/2);   % stay inside the 3.0 m lane
tracks.skidpad = build_track({ {'corner', R_skidpad, 360} }, min(ds_mesh, 0.5), true);
tracks.skidpad_radius = R_skidpad;

% Corner entries/exits on the illustrative layouts ramp their curvature over
% transition_m (build_track.m), so the car brakes and accelerates while
% turning as a driver does; without it the step-curvature layouts never
% exercise the combined (V, ay) envelope (review R3-L3). Placeholder ~ one
% car length of steering wind-on.
if nargin < 3 || isempty(transition_m)
    transition_m = 3.0;   % corner-entry/exit curvature ramp length [m] - a calibration
end                       % parameter (review R4-L7): pass a third argument to change it
ds_layout = min(ds_mesh, transition_m / 6);   % resolve each ramp with >= 6 nodes: with the
                                              % ramps, a 1 m mesh was 0.3% slow vs converged

%% Autocross example layout (D.11.1.1 envelope), ~0.83 km, tight/technical
% so that its average speed sits in the rule's 40-48 km/h target band
autox_segs = { ...
    {'straight', 20}, ...
    {'corner',  5, 180}, ...    % hairpin, 10 m OD (>= 9 m min, D.11.1.1.d)
    {'straight', 16}, ...
    {'corner', -12, 100}, ...   % constant turn, 24 m dia (D.11.1.1.c)
    {'straight', 15}, ...
    {'corner',  5.5, 170}, ...  % hairpin, 11 m OD
    {'straight', 18}, ...
    {'corner', 5.5, 80}, {'corner', -5.5, 160}, {'corner', 5.5, 160}, ...
    {'corner', -5.5, 160}, {'corner', 5.5, 160}, {'corner', -5.5, 80}, ... % slalom, D.11.1.1.e
    {'straight', 16}, ...
    {'corner', -12, 110}, ...   % 24 m dia
    {'straight', 18}, ...
    {'corner',  12, 100}, ...   % 24 m dia
    {'straight', 13}, ...
    {'corner', -12, 90}, {'corner', 12, 90}, ...  % chicane, D.11.1.1.f
    {'straight', 16}, ...
    {'corner',  6, 170}, ...    % hairpin, 12 m OD
    {'straight', 20}, ...
    {'corner', -12, 120}, ...   % 24 m dia
    {'straight', 15}, ...
    {'corner', 5.5, 90}, {'corner', -5.5, 90}, {'corner', 5.5, 90}, {'corner', -5.5, 90}, ... % chicane chain
    {'straight', 18}, ...
    {'corner', -12, 130}, ...   % 24 m dia
    {'straight', 16}, ...
    {'corner',  5, 170}, ...    % hairpin, 10 m OD
    {'straight', 20}, ...
    {'corner', -12, 110}, ...   % 24 m dia
    {'straight', 16}, ...
    {'corner',  11.5, 140}, ...  % 23 m dia, LEGAL MINIMUM constant turn
    {'straight', 16}, ...
    {'corner', -6, 170}, ...    % hairpin, 12 m OD
    {'straight', 18}, ...
    {'corner', 6, 90}, {'corner', -6, 90}, {'corner', 6, 90}, ... % small S
    {'straight', 15}, ...
    {'corner', -11.5, 130}, ... % 23 m dia
    {'straight', 18}, ...
    {'corner',  12, 110}, ...   % 24 m dia
    {'straight', 16}, ...
    {'corner', -5.5, 170}, ...  % hairpin, 11 m OD
    {'straight', 18} ...
};
% D.11.2.3: each run starts with the car STAGED "at a specific distance
% behind the starting line" and timing starts when it crosses the line, so
% the event is an open, standing-start run over the layout, not a flying
% lap (FIX 2026-09-24, review R1-L7: the flying lap was up to ~1.3% fast).
% The staging distance is set by the organisers per event -- placeholder.
autox_staging_m = 3.0;                             % placeholder, D.11.2.3.a
tracks.autocross_example = build_track([{ {'straight', autox_staging_m} }, autox_segs], ds_layout, false, transition_m);
tracks.autocross_example.timing_start_s = autox_staging_m;
% the same layout as a closed flying lap (flying-lap comparisons, or
% optimize_racing_line.m, which needs a closed track and a width -- set to
% the D.11.1.1.g minimum). NOTE: like endurance_example, this illustrative
% layout closes in distance/curvature only, not in the plane (see
% track.closure_gap_m): lap times are right, x/y plots show a gap.
tracks.autocross_loop = build_track(autox_segs, ds_layout, true, transition_m);
tracks.autocross_loop.width = 3.5;                 % m, D.11.1.1.g minimum track width

%% Endurance example layout (D.12.2.2 envelope), closed loop, one ~0.99 km lap
end_segs = { ...
    {'straight', 24}, ...
    {'corner',   7, 180}, ...   % hairpin, 14 m OD (>= 9 m min, D.12.2.2.d)
    {'straight', 20}, ...
    {'corner', -16, 100}, ...   % constant turn, 32 m dia (30-54 m, D.12.2.2.c)
    {'straight', 22}, ...
    {'corner', 7, 90}, {'corner', -7, 160}, {'corner', 7, 160}, {'corner', -7, 160}, {'corner', 7, 90}, ... % slalom
    {'straight', 20}, ...
    {'corner', -15, 110}, ...   % 30 m dia
    {'straight', 24}, ...
    {'corner',  15, 100}, ...   % 30 m dia
    {'straight', 16}, ...
    {'corner', -15, 90}, {'corner', 15, 90}, ...  % chicane
    {'straight', 22}, ...
    {'corner',   6, 170}, ...   % hairpin, 12 m OD
    {'straight', 25}, ...
    {'corner', -16, 120}, ...   % 32 m dia
    {'straight', 20}, ...
    {'corner', 7, 90}, {'corner', -7, 90}, {'corner', 7, 90}, {'corner', -7, 90}, ... % chicane chain
    {'straight', 22}, ...
    {'corner', -15, 130}, ...   % 30 m dia
    {'straight', 20}, ...
    {'corner', 6.5, 170}, ...   % hairpin, 13 m OD
    {'straight', 24}, ...
    {'corner', -15, 110}, ...   % 30 m dia
    {'straight', 20}, ...
    {'corner',  15, 140}, ...   % 30 m dia, near legal minimum
    {'straight', 20}, ...
    {'corner', -7, 170}, ...    % hairpin, 14 m OD
    {'straight', 22}, ...
    {'corner', 7, 90}, {'corner', -7, 90}, {'corner', 7, 90}, ... % small S
    {'straight', 18}, ...
    {'corner', -15, 130}, ...   % 30 m dia
    {'straight', 20}, ...
    {'corner',  15, 120}, ...   % 30 m dia
    {'straight', 22}, ...
    {'corner', -6.5, 170}, ...  % hairpin, 13 m OD
    {'straight', 22} ...
};
tracks.endurance_example = build_track(end_segs, ds_layout, true, transition_m);
tracks.endurance_example.width = 4.5;              % m, D.12.2.2 minimum track width (see header)
tracks.endurance_target_total_m = 22000; % D.12.2.1

end
