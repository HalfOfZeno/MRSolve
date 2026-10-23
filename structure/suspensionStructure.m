function S = suspensionStructure(car, opts)
%SUSPENSIONSTRUCTURE The structure layer of the suspension (14 Oct 2026):
% load cases from the car's own lap sim and the design factors
% (structure/loadCases.m), every corner solved at the loaded pose and
% evaluated as BOTH the inner and the outer wheel of each case
% (structure/cornerMemberForces.m), the worst tension / compression of
% every tube, the chassis pickup loads, and the tube schedule
% (structure/sizeTubes.m). What a geometry needs before it goes to CAD.
%
%   S = suspensionStructure(car)
%   S = suspensionStructure(car, opts)   opts.veh / .ggv / .V (as loadCases),
%                                        opts.cases (a loadCases output)
%   S.cases                   the load cases
%   S.front / S.rear:
%     .evaluations            struct array: case, side ('inner'|'outer'|
%                             'wheel'), tyre force, travel, rack, pose ok,
%                             member forces (cornerMemberForces output)
%     .perCase                table: case x member forces (N, tension +)
%     .members                struct array for sizeTubes (worst loads)
%     .tubes                  the tube schedule table
%     .pickups                table: chassis pickup x max |force| and the
%                             components at that case (N, car frame)
%     .ballJoints             max rod-end / ball-joint loads (N)
%     .note                   warnings (placeholder legs, singular poses)
%   S.summary                 one-line strings for reports
if nargin < 2 || isempty(opts), opts = struct(); end
st = getfield_or(car, 'structure', structureDefaults());
car = carDerive(car);
LC = getfield_or(opts, 'cases', []);
if isempty(LC), LC = loadCases(car, opts); end
S.cases = LC;
[hpF, hpR] = carHardpoints(car);
S.front = evalCorner(hpF, car.derived.sweepFront, car.derived.wheelRateFront_Npmm, car.derived, 'front');
S.rear  = evalCorner(hpR, car.derived.sweepRear,  car.derived.wheelRateRear_Npmm,  car.derived, 'rear');
S.settings = st;
S.summary = {};
for c = {'front', 'rear'}
    T = S.(c{1}).tubes;
    bad = T(~T.ok, :);
    S.summary{end+1} = sprintf('%s: heaviest member %s (%.0f N compression / %.0f N tension), tube schedule %s; %d of %d members need a tube beyond the catalogue', ...
        c{1}, char(T.Member(find(T.Compression_N == max(T.Compression_N), 1))), max(T.Compression_N), max(T.Tension_N), ...
        strjoin(arrayfun(@(k) sprintf('%s %.1fx%.2f', char(T.Member(k)), T.OD_mm(k), T.Wall_mm(k)), 1:height(T), 'UniformOutput', false), ', '), height(bad), height(T)); %#ok<AGROW>
end

    function R = evalCorner(hp, sweep, wheelRate, d, which)
        dC = deriveCornerGeometry(hp);
        isFront = strcmp(which, 'front');
        if isFront, keys = {'FL', 'FR'}; else, keys = {'RL', 'RR'}; end
        half = car.steering.rackTravel_mm / 2;
        degPerMm = getfield_or(d, 'steerPerRackMm_degPerMm', 0.2);
        ok = sweep.converged & isfinite(sweep.wheelTravel);
        if isFront, stroke = d.strokeFront; else, stroke = d.strokeRear; end
        tLo = max(-stroke.usableDroopMm, min(sweep.wheelTravel(ok))); tHi = min(stroke.usableBumpMm, max(sweep.wheelTravel(ok)));
        travelOf = @(Fz, Fz0) min(max((Fz - Fz0) / max(wheelRate, 1e-6), tLo), tHi);   % the wheel moves by the load change over the wheel rate, inside the usable travel
        R.evaluations = struct('case', {}, 'side', {}, 'tyreForce', {}, 'travel_mm', {}, 'rack_mm', {}, 'thetaL', {}, 'converged', {}, 'forces', {});
        R.note = {};
        Lk = getfield_or(d, ['linkage' upper(which(1)) which(2:end)], struct());
        if any(getfield_or(Lk, 'apexPlaceholder', [false false]))
            R.note{end+1} = 'wishbone inboard legs are the 70 mm solver placeholder: leg forces are not a design (the real pickup spacing sets them)';
        end
        memberNames = {'upperFront', 'upperRear', 'lowerFront', 'lowerRear', 'tieRod', 'pushrod', 'damper'};
        for ic = 1:numel(LC)
            c = LC(ic);
            fL = c.corners.(keys{1}); fR = c.corners.(keys{2});
            Fz0 = c.staticFz(1 + 2 * ~isFront);
            subs = {};
            if strcmp(c.kind, 'design')
                subs{end+1} = {'wheel', fL}; %#ok<AGROW>
            else
                subs{end+1} = {'inner', fL}; %#ok<AGROW>                          % left turn: the left wheel is inside
                fRm = fR .* [1 -1 1];                                              % the right wheel's load, mirrored onto the left corner
                if norm(fRm - fL) > 1, subs{end+1} = {'outer', fRm}; end %#ok<AGROW>
            end
            for q = 1:numel(subs)
                side = subs{q}{1}; f = subs{q}{2};
                travel = travelOf(f(3), Fz0);
                th = interp1(sweep.wheelTravel(ok), sweep.thetaL(ok), travel, 'linear', 'extrap');
                rack = 0;
                if isFront && abs(c.ay) > 0
                    rack = min(half, abs(c.ay) / 9.81 * car.steering.steerOuterDegPerG / max(degPerMm, 1e-6));
                    % the outer wheel toes in, the inner toes out: pick the rack sign that gives it
                    [pA, fA] = solveCornerPose(hp, dC, th, rack); [pB, fB] = solveCornerPose(hp, dC, th, -rack);
                    [~, toeA] = computeCamberToe(pA.spinAxis, hp.side); [~, toeB] = computeCamberToe(pB.spinAxis, hp.side);
                    wantIn = strcmp(side, 'outer');
                    if fA.converged && fB.converged && ((toeA < toeB) ~= wantIn), rack = -rack; end
                end
                [pose, flags] = solveCornerPose(hp, dC, th, rack);
                if ~flags.converged
                    R.note{end+1} = sprintf('%s / %s: pose did not converge at %.0f mm travel, %.0f mm rack - loads taken at ride', c.name, side, travel, rack); %#ok<AGROW>
                    pose = solveCornerPose(hp, dC, 0, 0);
                end
                Fm = cornerMemberForces(hp, dC, pose, f, struct('FxAtWheelCentre', c.FxAtWheelCentre && ~isFront));
                if ~Fm.ok, R.note{end+1} = sprintf('%s / %s: upright equilibrium ill-conditioned (near-parallel legs)', c.name, side); end %#ok<AGROW>
                R.evaluations(end+1) = struct('case', c.name, 'side', side, 'tyreForce', f, 'travel_mm', travel, 'rack_mm', rack, 'thetaL', th, 'converged', flags.converged, 'forces', Fm); %#ok<AGROW>
            end
        end
        % per-case table and the worst loads per member
        E = R.evaluations; n = numel(E);
        M = zeros(n, numel(memberNames));
        for i = 1:n, for j = 1:numel(memberNames), M(i, j) = E(i).forces.members.(memberNames{j}); end, end
        R.perCase = array2table(round(M), 'VariableNames', memberNames);
        R.perCase = addvars(R.perCase, {E.case}', {E.side}', round([E.travel_mm]'), 'Before', 1, 'NewVariableNames', {'Case', 'Side', 'Travel_mm'});
        R.members = struct('name', {}, 'length_mm', {}, 'tension_N', {}, 'compression_N', {}, 'tensionCase', {}, 'compressionCase', {});
        for j = 1:numel(memberNames)
            [t, it] = max(M(:, j)); [cmp, icmp] = min(M(:, j));
            R.members(end+1) = struct('name', memberNames{j}, 'length_mm', E(1).forces.members.lengths_mm.(memberNames{j}), ...
                'tension_N', max(t, 0), 'compression_N', max(-cmp, 0), 'tensionCase', [E(it).case ' / ' E(it).side], 'compressionCase', [E(icmp).case ' / ' E(icmp).side]); %#ok<AGROW>
        end
        tubeMembers = R.members(~strcmp({R.members.name}, 'damper'));           % the damper is a bought part
        R.tubes = sizeTubes(tubeMembers, st);
        % pickups: max |force| on the chassis at each point, with the case
        pk = {'upperFront', 'upperRear', 'lowerFront', 'lowerRear', 'tieRodInner', 'rockerPivot', 'damperChassis'};
        rows = cell(numel(pk), 6);
        for j = 1:numel(pk)
            mags = arrayfun(@(e) norm(e.forces.pivots.(pk{j})), E);
            [mx, im] = max(mags); v = E(im).forces.pivots.(pk{j});
            rows(j, :) = {pk{j}, round(mx), round(v(1)), round(v(2)), round(v(3)), [E(im).case ' / ' E(im).side]};
        end
        R.pickups = cell2table(rows, 'VariableNames', {'Pickup', 'Max_N', 'Fx_N', 'Fy_N', 'Fz_N', 'Case'});
        R.ballJoints = struct('upper_N', max(arrayfun(@(e) e.forces.ballJoints.upper_N, E)), 'lower_N', max(arrayfun(@(e) e.forces.ballJoints.lower_N, E)), ...
            'tieRodOuter_N', max(arrayfun(@(e) e.forces.ballJoints.tieRodOuter_N, E)));
        R.pivotShearMax_N = max(cell2mat(arrayfun(@(e) [e.forces.pivotShear_N.upperFront, e.forces.pivotShear_N.upperRear, e.forces.pivotShear_N.lowerFront, e.forces.pivotShear_N.lowerRear], E, 'UniformOutput', false)'), [], 1);
    end
end
