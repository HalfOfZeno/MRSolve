function [carOut, S] = stageMass(car, opts)
%STAGEMASS The car-statics stage of the whole-car optimizer (24 Oct 2026):
% the component POSITIONS (weight bias, CG height, yaw inertia) through
% mass/optimizeMassLayout.m - masses are inputs, positions the variables,
% boxed by mass/layoutEnvelope.m.
%
%   [carOut, S] = stageMass(car, opts)
%     opts.massFixed   component names to hold where they are (default the
%                      two wings: their place is an aero decision)
%     opts.fixed       the universal list: 'mass.frontFraction' / 'mass.cgHeight_m'
%                      held = the layout is kept (those are what the stage moves)
%     opts.quick       coarser (frontFraction, cgHeight) points map
%     opts.bench, opts.map, opts.wIzz, opts.progress  as optimizeMassLayout
%   S = optimizeMassLayout's R plus .accepted, .note, .lines
%
% WHY FIRST. Weight distribution and CG height set the static base every
% later stage tunes around: the roll-stiffness split that balances the car
% (setup) is a function of the front weight fraction, the aero balance is
% judged against the mass balance (designAero's neutral CoP), and the
% kinematic targets (roll centre heights, anti-geometry) are set against
% the CG height - so the statics go first, then the kinematics, then aero,
% then the elastic setup (Smith, Tune to Win: "get the basics right first").
if nargin < 2 || isempty(opts), opts = struct(); end
F = fixedSpec(getfield_or(opts, 'fixed', {}), car);
carOut = car;
S = struct('accepted', false, 'note', '', 'lines', {{}}, 'held', {{}});
if ~getfield_or(car.mass, 'useComponents', false)
    S.note = 'car.mass.useComponents is false: the mass scalars are typed, not derived from a layout - nothing to place (switch the component table on to optimize the layout)';
    S.lines = {['mass: ' S.note]}; return
end
heldPaths = intersect(F.paths, {'mass.frontFraction', 'mass.cgHeight_m', 'mass.Izz_kgm2'});
if ~isempty(heldPaths)
    S.held = heldPaths; S.note = ['held: ' strjoin(heldPaths, ', ') ' - the layout is what sets them, so it is kept'];
    S.lines = {['mass: ' S.note]}; return
end
mo = struct();
for f = {'bench', 'map', 'wIzz', 'progress'}
    if isfield(opts, f{1}), mo.(f{1}) = opts.(f{1}); end
end
mo.fixed = getfield_or(opts, 'massFixed', {'Front wing', 'Rear wing'});
if getfield_or(opts, 'quick', false)
    mo.frontFrac = getfield_or(opts, 'frontFrac', 0.40:0.04:0.54); mo.cgH = getfield_or(opts, 'cgH', 0.22:0.04:0.32);
end
try
    [c2, R] = optimizeMassLayout(car, mo);
catch ME
    S.note = ['optimizeMassLayout failed: ' ME.message]; S.lines = {['mass: ' S.note]}; return
end
fn = fieldnames(R);
for k = 1:numel(fn), S.(fn{k}) = R.(fn{k}); end
S.accepted = R.J < R.J0 - 1e-9;
if S.accepted, carOut = c2; end
S.note = sprintf('%d components moved; front fraction %.3f -> %.3f, CG height %.0f -> %.0f mm, Izz %.1f -> %.1f kg m^2 (map points %.1f -> %.1f)', ...
    height(R.moves), R.before.frontFraction, R.after.frontFraction, 1000 * R.before.cgHeight_m, 1000 * R.after.cgHeight_m, R.before.Izz_kgm2, R.after.Izz_kgm2, R.points0, R.points);
S.lines = [{['mass: ' S.note]}; R.lines(:)];
end
