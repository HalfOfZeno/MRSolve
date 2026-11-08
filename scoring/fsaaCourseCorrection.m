function [TminEns, info] = fsaaCourseCorrection(Tfsaa_s, basis, ensembleTracks, fsaaLayouts, refCar)
%FSAACOURSECORRECTION Carry competition Autocross / Endurance winning times from the competition's OWN course layouts onto
% the scoring ensemble's courses (length-ratio correction through a reference car).
%
%   [TminEns, info] = fsaaCourseCorrection(Tfsaa_s, basis, ensembleTracks, fsaaLayouts, refCar)
%
%   Tmin_ens(e) = T_FSAA(e) * t_sim_ens(e) / t_sim_FSAA(e),   e = Autocross, Endurance
%
% WHY: the FS Alpe Adria 2026 CV winners' Autocross / Endurance times were driven on the FSAA 2026 courses; fsScoreCar
% times a car on a generated rule-course ensemble (ctx.tracks) of different length and corner mix. Dividing a real time
% by a sim time on a different course mixes course length into the score. The ratio of ONE reference car's sim times on
% the two course sets moves the winner's time onto the ensemble (assumption: the course change scales the winner's time
% like it scales the reference car's).
%
% INPUTS (all explicit; no files are read here)
%   Tfsaa_s         1 x 2 s, [Autocross Endurance] competition winning times
%   basis           1 x 2 cellstr, time basis of each entry of Tfsaa_s: 'lap' (one run / one lap of the course) or
%                   'total' (whole event = fsaaLayouts.enduranceLaps laps; Endurance only)
%   ensembleTracks  ctx.tracks (.autocross / .endurance: 1 x n cells of lap_sim tracks)
%   fsaaLayouts     struct: .autocross, .endurance = lap_sim track structs of the FSAA 2026 courses (build_track /
%                   import_gps_track), .enduranceLaps = laps driven (needed when basis{2} is 'total')
%   refCar          reference car struct, simulated AS GIVEN (QSS, its own setup and car.sim.ayScale)
% OUTPUTS
%   TminEns         1 x 2 s, on fsScoreCar's time basis: [mean AX lap on the ensemble, mean Endurance LAP on the ensemble]
%   info            .ratio (1 x 2), .tSimEns_s, .tSimFsaa_s (on the basis of Tfsaa_s), .basis, .refCarHash
%
% Errors (fsaaCourseCorrection:noLayout) when no FSAA layout is supplied: until the FSAA 2026 courses are modelled there
% is no defensible AX / Endurance Tmin from the CV results (see NOTES of MRSolve Step 1 for the alternatives).
if nargin < 5
    error('fsaaCourseCorrection:args', 'fsaaCourseCorrection(Tfsaa_s, basis, ensembleTracks, fsaaLayouts, refCar): all five inputs are required.');
end
if isempty(fsaaLayouts) || ~isstruct(fsaaLayouts) || ~isfield(fsaaLayouts, 'autocross') || ~isfield(fsaaLayouts, 'endurance') ...
        || isempty(fsaaLayouts.autocross) || isempty(fsaaLayouts.endurance)
    error('fsaaCourseCorrection:noLayout', ['No FSAA 2026 course layout supplied (fsaaLayouts.autocross / .endurance). The FSAA26 CV ' ...
        'Autocross / Endurance times belong to the FSAA 2026 courses, not to the scoring ensemble, so they cannot be used as ' ...
        'Tmin until those layouts are modelled (build_track / import_gps_track) and passed in. Use TminSource ' ...
        '''legacy-FSG26-scaled'' meanwhile, or supply the layouts.']);
end
if isempty(refCar) || ~isstruct(refCar)
    error('fsaaCourseCorrection:refCar', 'A reference car struct is required for the sim-time ratio.');
end
Tfsaa_s = reshape(Tfsaa_s, 1, []);
if numel(Tfsaa_s) ~= 2 || any(~isfinite(Tfsaa_s)) || any(Tfsaa_s <= 0)
    error('fsaaCourseCorrection:T', 'Tfsaa_s must be 1 x 2 positive finite times [Autocross Endurance] (s).');
end
if ~iscellstr(basis) || numel(basis) ~= 2 || ~all(ismember(basis, {'lap', 'total'})) %#ok<ISCLSTR>
    error('fsaaCourseCorrection:basis', 'basis must be a 1 x 2 cellstr of ''lap'' / ''total''.');
end
if strcmp(basis{1}, 'total')
    error('fsaaCourseCorrection:basis', 'Autocross time basis ''total'' is not defined: give the best single run (''lap'').');
end
nLapsEnd = 1;
if strcmp(basis{2}, 'total')
    if ~isfield(fsaaLayouts, 'enduranceLaps') || isempty(fsaaLayouts.enduranceLaps) || ~isfinite(fsaaLayouts.enduranceLaps) || fsaaLayouts.enduranceLaps < 1
        error('fsaaCourseCorrection:laps', 'Endurance time basis is ''total'': fsaaLayouts.enduranceLaps (laps driven at FSAA 2026) is required.');
    end
    nLapsEnd = fsaaLayouts.enduranceLaps;
end
% the reference car, built exactly as fsScoreCar's event-time path builds a car (QSS, level 'standard')
car = carRederiveTotals(refCar); car.model = 'qss';
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
car = carDerive(car, 'standard');
veh = build_vehicle(car); ggv = build_ggv(veh, car.sim.V_grid_mps);
lapT = @(tr) getfield(lap_sim(tr, veh, ggv, 1), 'lap_time'); %#ok<GFLD>
tEns = [mean(cellfun(lapT, ensembleTracks.autocross)), mean(cellfun(lapT, ensembleTracks.endurance))];
tFs = [lapT(fsaaLayouts.autocross), lapT(fsaaLayouts.endurance) * nLapsEnd];
ratio = tEns ./ tFs;
TminEns = Tfsaa_s .* ratio;
rc = refCar; if isfield(rc, 'derived'), rc = rmfield(rc, 'derived'); end
info = struct('ratio', ratio, 'tSimEns_s', tEns, 'tSimFsaa_s', tFs, 'basis', {basis}, 'enduranceLaps', nLapsEnd, ...
    'refCarHash', contentHash(rc), 'formula', 'Tmin_ens = T_FSAA * t_sim_ens / t_sim_FSAA (reference car, QSS, n_loops 1)');
end
