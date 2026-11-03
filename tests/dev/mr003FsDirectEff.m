function [P, T, per, X] = mr003FsDirectEff(car, ctx, Vc, Tmin, EFref, opts)
%MR003FSDIRECTEFF FS 2027 dynamic points INCLUDING Efficiency (D 9.4) for a full-aero car, simulated directly (3 Nov 2026).
%   per = [accel skid autocross endurance efficiency]; T = [accel skid AX endLap]; X = details (fuel, laps, bars, k)
%   EFref.EFmin  the field's best Efficiency Factor (s^2 kg); see dev_mr003_stage5.m for how it is set
%   opts.arb / opts.k   reuse a bar pair / grip calibration (they do not change with gearing or the rev limit)
%   opts.endRedline     Endurance-only rev limit (rpm): a fuel-saving engine map for Endurance + Efficiency only
if nargin < 6, opts = struct(); end
c = aeroConfig(car, 'full'); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
if isfield(c.sim, 'ayScale'), c.sim = rmfield(c.sim, 'ayScale'); end
A = getfield_or(opts, 'arb', []);
if isempty(A), c = bestArbMMM(c, [], [], unique(Vc([1 end])), struct('coarse', true)); A = [c.setup.arbFront_NmPerDeg c.setup.arbRear_NmPerDeg];
else, c.setup.arbFront_NmPerDeg = A(1); c.setup.arbRear_NmPerDeg = A(2); end
k = getfield_or(opts, 'k', []); if isempty(k), k = ayCalibration(c, Vc, @mmdOneSided); end
c.sim.ayScale = k;
[~, info] = eventPoints('points', c, ctx); T = info.times; veh = info.veh; ggv = info.ggv;
rl = getfield_or(opts, 'endRedline', []);
if ~isempty(rl) && rl < c.powertrain.engine.redline_rpm
    ce = c; ce.powertrain.engine.redline_rpm = rl; if isfield(ce, 'derived'), ce = rmfield(ce, 'derived'); end
    [~, ie] = eventPoints('points', ce, ctx); T(4) = ie.times(4); veh = ie.veh; ggv = ie.ggv;
end
trs = ctx.tracks.endurance; fk = zeros(1, numel(trs)); Lm = fk;
for q = 1:numel(trs)
    rr = lap_sim(trs{q}, veh, ggv, 1); Fq = fuelModelSI(rr, veh); fk(q) = Fq.fuel_kg; Lm(q) = Fq.lap_m;
end
nL = round(22000 / mean(Lm));                       % FS D 7.1.3: ~22 km
E = mean(fk) * nL; Ttot = T(4) * nL;
per = [fsScore2027Per(T, Tmin), fsEfficiency2027(Ttot, E, EFref.EFmin)];
P = sum(per);
X = struct('fuel_kg', E, 'fuel_L', E / 0.745, 'laps', nL, 'Tend_total_s', Ttot, 'arb', A, 'k', k, 'EF', Ttot^2 * E);
end

function p = fsScore2027Per(T, Tmin), [~, p] = fsScore2027(T, Tmin); end
