% dev_mr005f_accept (5 Nov 2026, MR005-F): ACCEPTANCE GATES on the R2 car, each judged against MR005 design A (same
% stations, same rules), run beside CAD (they change geometry only if a gate fails).
%   steering  steeringSystem: handwheel effort at the limit (MF aligning torque + trail x Fy + SCRUB x Fx), hairpin as a
%             handwheel angle, lock-to-lock, rule rows - the test of the front's scrub-band miss
%   brakes    brake_torque_capacity vs the tyre-limited braking force at the car's peak deceleration
%   compliance linkCompliance per corner (toe / camber per kN), MR005-F vs design A
%   transient transientGate(design A, MR005-F): the 7-DOF must not say the car got worse to drive (step steer, slalom,
%             trail brake)
%   tyre box  tyreRobustness: does MR005-F beat design A across the tyre-uncertainty box (win rate; plan target >= 80 %)
%   fabrication weldabilityCheck on the stations + every R2 tab foot; packagingEnvelopes (keep-outs, free fuel volume)
% Writes reports/MR005F/R2/MR005F_acceptance.mat and MR005F_acceptance.txt.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005F'); od = fullfile(out, 'R2');
fid = fopen(fullfile(od, 'MR005F_acceptance.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
say('MR005-F acceptance gates, %s\n', datestr(now));
PK = load(fullfile(od, 'package.mat')); cF = PK.carF; cA = mr005fAero(carMR005());   % design A at the same aero target
Ly = load(mr005fLayout()); A = struct();
cars = {'design A', cA; 'MR005-F', cF};
% steering
try
    for k = 1:2
        S = steeringSystem(cars{k, 2}); A.steer.(matlab.lang.makeValidName(cars{k, 1})) = S;
        say('steering %-9s: %s\n', cars{k, 1}, jsonencode(rmfieldIf(S)));
    end
catch err, say('steering failed: %s\n', err.message); end
% brakes
try
    for k = 1:2
        veh = build_vehicle(cars{k, 2}); [Ff, Fr] = brake_torque_capacity(veh);
        m = massProperties(cars{k, 2}).total_kg; need = m * 9.81 * 1.9;   % ~1.9 g peak braking (MR005 load cases: 19.2 m/s^2)
        say('brakes %-9s: hardware %.0f N front + %.0f N rear = %.0f N vs tyre-limited %.0f N at 1.9 g -> margin %.0f %%\n', cars{k, 1}, Ff, Fr, Ff + Fr, need, 100 * ((Ff + Fr) / need - 1));
    end
catch err, say('brakes failed: %s\n', err.message); end
% link compliance
try
    for k = 1:2
        c = carDerive(cars{k, 2});
        for ax = {'front', 'rear'}
            hp = c.geometry.(['hp' upper(ax{1}(1)) ax{1}(2:end)]); [C, ~] = linkCompliance(hp, deriveCornerGeometry(hp), c, ax{1});
            say('compliance %-9s %-5s: toe %.3f deg/kN, camber %.3f deg/kN (per outboard Fy)\n', cars{k, 1}, ax{1}, 1000 * C.toePerFy, 1000 * C.camberPerFy);
        end
    end
catch err, say('compliance failed: %s\n', err.message); end
% fabrication
try
    T = PK.R.mountFlags; P = cell2mat(cellfun(@(n) PK.R.FM.loadPoint.(n), T.loadPoint, 'UniformOutput', false));
    W = weldabilityCheck(Ly.S, struct('tabs', P(P(:, 2) > 0, :))); A.weld = W;
    say('weldability: %d flags (report only)\n', height(W)); writetable(W, fullfile(od, 'MR005F_weldability.csv'));
catch err, say('weldability failed: %s\n', err.message); end
try
    [Pe, info] = packagingEnvelopes(Ly.S, cF, struct('massTable', massProperties(cF).table)); A.env = Pe;
    say('envelopes: %d placed (%d engine voxels as obstacle), max shift from mass-table CoM %.0f mm\n', nnz(~any(isnan(Pe.lo), 2)), info.nEngine, max(vecnorm(Pe.shift_mm, 2, 2)));
    writetable(Pe, fullfile(od, 'MR005F_envelopes.csv'));
catch err, say('envelopes failed: %s\n', err.message); end
% transient gate
try
    t0 = tic; [ok, why, Tg] = transientGate(cA, cF); A.transient = struct('ok', ok, 'why', {why}, 'T', Tg);
    say('transient gate (MR005-F vs design A): %s - %s (%.0f s)\n', ternary(ok, 'PASS', 'FAIL'), strjoinIf(why), toc(t0));
catch err, say('transient gate failed: %s\n', err.message); end
% tyre box
try
    t0 = tic; TR = tyreRobustness({'design A', cA; 'MR005-F', cF}); A.tyre = TR;
    say('tyre box (%.0f s):\n', toc(t0)); disp(TR.summary); fprintf(fid, '%s\n', evalc('disp(TR.summary)'));
    if istable(TR.summary), writetable(TR.summary, fullfile(od, 'MR005F_tyre_box.csv')); end
catch err, say('tyre box failed: %s\n', err.message); end
save(fullfile(od, 'MR005F_acceptance.mat'), 'A');
say('ACCEPT DONE %s\n', datestr(now)); fclose(fid);

function y = ternary(c, a, b), if c, y = a; else, y = b; end, end
function s = strjoinIf(w), if iscell(w), s = strjoin(w, '; '); else, s = char(string(w)); end, end
function S = rmfieldIf(S)
% scalars and short vectors only, for a one-line report
if ~isstruct(S), return, end
f = fieldnames(S);
for k = 1:numel(f)
    v = S.(f{k}); keep = (isnumeric(v) || islogical(v)) && numel(v) <= 4 || ischar(v) && numel(v) < 80;
    if isstruct(v) && isscalar(v), S.(f{k}) = rmfieldIf(v); elseif ~keep, S = rmfield(S, f{k}); end
end
end
