function opts = track_gen_params_default(event, opts_in)
%TRACK_GEN_PARAMS_DEFAULT Default parameters for generate_procedural_track,
%with an event-specific baseline (Autocross vs Endurance) that you can
%override field-by-field via opts_in.
%
%   opts = track_gen_params_default('autocross')
%   opts = track_gen_params_default('autocross', struct('n_waypoints', 14))
%
% Fields:
%   seed               : RNG seed for reproducibility. [] (default) draws
%                        a fresh random seed each call -- pass a specific
%                        integer to exactly reproduce a generated track.
%   target_length_m    : approximate desired lap length [m] (actual
%                        result typically lands within ~15% of this)
%   n_waypoints        : number of loop "corner" waypoints (more = more,
%                        tighter turns for the same length)
%   radius_jitter_frac : 0-1, how much each waypoint's distance from the
%                        loop center varies vs. a perfect circle
%   angle_jitter_frac  : 0-1, how much each waypoint's angular spacing
%                        varies vs. perfectly even spacing
%   min_radius_m       : hard safety clamp -- no corner will be tighter
%                        than this radius, regardless of jitter
%   smoothing_window_m : circular moving-average window [m] applied to
%                        the (analytic) spline curvature
%   samples_per_seg    : spline points generated per waypoint segment
%                        (curve smoothness before arc-length resampling)
%   ds_mesh            : output node spacing [m]
%   width_m            : nominal track width, for plotting/animation only
%                        (the point-mass lap sim itself has no track
%                        width -- centerline curvature is all it uses)
%
% NOTE: this approximates the FSAE dynamic-event ENVELOPE (corner radius
% range, track width) via a smooth closed spline. It does not check every
% individual rulebook clause (max straight length, slalom cone spacing,
% etc.) since those are properties of a discrete segment list, not a
% continuous curve -- for an exact rules-checked layout use
% track/tracks_fsae.m or hand-build one with track/build_track.m.

if nargin < 2, opts_in = struct(); end

d = struct();
d.seed            = [];
d.samples_per_seg = 64;   % parameter samples per waypoint segment (curvature is analytic, so this only sets
                          % the interpolation grid; generate_procedural_track.m uses at least 64)
d.ds_mesh         = 1.0;

switch lower(event)
    case 'autocross'
        d.target_length_m   = 800;   % D.11.1.1: ~0.80 km per run
        d.n_waypoints        = 10;
        d.radius_jitter_frac = 0.35;
        d.angle_jitter_frac  = 0.5;
        d.min_radius_m       = 4.5;  % hairpin floor, OD >= 9 m (D.11.1.1.d)
        d.smoothing_window_m = 6;
        d.width_m            = 3.5;  % min track width (D.11.1.1)
    case 'endurance'
        d.target_length_m   = 1500;
        d.n_waypoints        = 14;
        d.radius_jitter_frac = 0.35;
        d.angle_jitter_frac  = 0.5;
        d.min_radius_m       = 4.5;  % hairpin floor, OD >= 9 m (D.12.2.2)
        d.smoothing_window_m = 8;
        d.width_m            = 4.5;  % min track width (D.12.2.2)
    otherwise
        error('track_gen_params_default:unknownEvent', ...
            'Procedural generation only supports ''autocross'' or ''endurance'', got ''%s''.', event);
end

opts = d;
fn = fieldnames(opts_in);
for i = 1:numel(fn)
    opts.(fn{i}) = opts_in.(fn{i});
end

end
