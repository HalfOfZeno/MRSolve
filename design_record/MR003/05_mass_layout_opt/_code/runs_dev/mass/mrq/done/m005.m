% levers alone, on the baseline model, sizing = r6Size2 logic (msSize default) unless stated
rehash; EV = @(M, varargin) msEval(M, I5, car5, LC5, opt, varargin{:});
add = @(RES, nm, r) [RES, struct('name', nm, 'r', r)];
fprintf('--- lever 1: roll-hoop tube (cls hoop -> tube H; plate stand-ins keep A) ---\n');
fprintf('rows using tube A in Mbase by class: '); T0 = B.Mbase.members; u = unique(T0.cls(strcmp(T0.tube, 'A'))); fprintf('%s ', u{:}); fprintf('\n');
hoopT = {'H 25.4x2.413', [25.4 2.413]; 'H 25x2.5', [25 2.5]; 'H 26.9x2.3', [26.9 2.3]; 'H 28.575x2.108', [28.575 2.1082]; 'H 30x2.0', [30 2.0]};
for k = 1:size(hoopT, 1)
    M = B.Mbase; M.tubes.H = hoopT{k, 2}; M.members.tube(strcmp(M.members.cls, 'hoop')) = {'H'};
    r = EV(M, struct('ladder', {{'N','C','B','H'}})); msRow(hoopT{k, 1}, r, r0); RES = add(RES, hoopT{k, 1}, r);
    g = r.gt(ismember(r.gt.status, {'gusset','FAIL'}) & strcmp(r.gt.tube, 'H'), :); if ~isempty(g), disp(g); end
end
fprintf('--- lever 3: a size below N for the non-rule members that start at N ---\n');
smallT = {'S 15.875x0.889', [15.875 0.889]; 'S 12.7x0.889', [12.7 0.889]; 'S 16x1.0', [16 1.0]; 'S 12.7x0.711', [12.7 0.7112]};
nonRule = ismember(T0.cls, {'non-primary', 'stiffness', 'strength', 'mount'}) & strcmp(T0.tube, 'N');
for k = 1:size(smallT, 1)
    M = B.Mbase; M.tubes.S = smallT{k, 2}; M.members.tube(nonRule) = {'S'};
    r = EV(M, struct('ladder', {{'S','N','C','B','A'}})); msRow(smallT{k, 1}, r, r0); RES = add(RES, smallT{k, 1}, r); fprintf('    %s\n', r.tubeCount);
    r = EV(M, struct('ladder', {{'S','N','C','B','A'}}, 'oneRung', true)); msRow([smallT{k, 1} ' oneRung'], r, r0); RES = add(RES, [smallT{k, 1} ' oneRung'], r); fprintf('    %s\n', r.tubeCount);
end
M = B.Mbase; M.tubes.S2 = [12.7 0.889]; M.tubes.S = [15.875 0.889]; M.members.tube(nonRule) = {'S2'};
r = EV(M, struct('ladder', {{'S2','S','N','C','B','A'}}, 'oneRung', true)); msRow('S2 12.7 + S 15.875 oneRung', r, r0); RES = add(RES, 'S2+S oneRung', r); fprintf('    %s\n', r.tubeCount);
M = B.Mbase; M.tubes.S2 = [12.7 0.889]; M.tubes.S = [15.875 0.889]; M.tubes.P = [22.225 0.889]; M.tubes.Q = [25.4 0.889]; M.members.tube(nonRule) = {'S2'};
r = EV(M, struct('ladder', {{'S2','S','N','P','Q','C','B','A'}}, 'oneRung', true)); msRow('rich ladder (8 sizes) oneRung', r, r0); RES = add(RES, 'rich ladder oneRung', r); fprintf('    %s\n', r.tubeCount);
fprintf('--- lever 5: builder options toggled one at a time (reference sel PTCU+F1x) ---\n');
tog = {'+PMEC', {'PTCU','F1x','PMEC'}; '+PTEC', {'PTCU','F1x','PTEC'}; '+RFR', {'PTCU','F1x','RFR'}; '+CEEC', {'PTCU','F1x','CEEC'}; '+BXFT', {'PTCU','F1x','BXFT'}; ...
    '+cockpitFloorX', {'PTCU','F1x','cockpitFloorX'}; '+noFloorXbb', {'PTCU','F1x','noFloorXbb'}; '+noBhDiag', {'PTCU','F1x','noBhDiag'}; '-PTCU', {'F1x'}; '-F1x', {'PTCU'}; ...
    '+CLDLr (extra)', {'PTCU','F1x','CLDLr'}; '+CUDHr (extra)', {'PTCU','F1x','CUDHr'}; '+RFR+CEEC', {'PTCU','F1x','RFR','CEEC'}};
for k = 1:size(tog, 1)
    try, M = msBuild(I5, tog{k, 2}, mounts0, B.legs); r = EV(M); catch e, r = r0; r.err = e.message; end
    msRow(['opt ' tog{k, 1}], r, r0); RES = add(RES, ['opt ' tog{k, 1}], r);
end
fprintf('--- lever 6: gussets versus upsizing ---\n');
r = EV(B.Mbase, struct('noGusset', true)); msRow('no gusset credit where a rung exists', r, r0); RES = add(RES, 'noGusset', r); fprintf('    %s\n', r.tubeCount);
disp(r.gt(ismember(r.gt.status, {'gusset','FAIL'}), :));
fprintf('--- lever 7: r6Final additions waived ---\n');
M = msBuild(I5, B.sel, mounts0, B.legs, struct('rack', false)); r = EV(M); msRow('waive rack lateral RK-RK_', r, r0); RES = add(RES, 'waive rack', r);
M = msBuild(I5, B.sel, mounts0, B.legs, struct('cfloor', false)); r = EV(M); msRow('waive rear C floor', r, r0); RES = add(RES, 'waive cfloor', r);
for k = 1:height(M.members), if ismember(M.members.a{k}, {'CU','CL','PB','PM'}) && ismember(M.members.b{k}, {'PM','PB','PT'}), fprintf('    %s-%s base %s sized %s\n', M.members.a{k}, M.members.b{k}, M.members.tube{k}, r.Ms.members.tube{k}); end, end
M = msBuild(I5, B.sel, mounts0, B.legs, struct('rack', false, 'cfloor', false)); r = EV(M); msRow('waive both', r, r0); RES = add(RES, 'waive both', r);
fprintf('--- lever 8 (sensitivity only): bump 2.5 g ---\n');
ib = find(startsWith({LC5.name}, 'Bump')); ic = find(startsWith({LC5.name}, 'Curb'));
fprintf('bump case "%s": Fz/staticFz = %s; curb "%s": Fz/static %s Fy/static %s\n', LC5(ib).name, mat2str(structfun(@(v) v(3), LC5(ib).corners)' ./ LC5(ib).staticFz, 4), LC5(ic).name, ...
    mat2str(structfun(@(v) v(3), LC5(ic).corners)' ./ LC5(ic).staticFz, 4), mat2str(structfun(@(v) v(2), LC5(ic).corners)' ./ LC5(ic).staticFz, 4));
LCb = LC5; fn = fieldnames(LCb(ib).corners); for k = 1:numel(fn), LCb(ib).corners.(fn{k}) = LCb(ib).corners.(fn{k}) * 2.5 / 3; end; LCb(ib).name = 'Bump 2.5 g vertical (one wheel)';
r = msEval(B.Mbase, I5, car5, LCb, opt); msRow('bump 2.5 g (curb unchanged)', r, r0); RES = add(RES, 'bump2.5', r);
LCc = LCb; for k = 1:numel(fn), v = LCc(ic).corners.(fn{k}); v(3) = v(3) * 2.5 / 3; LCc(ic).corners.(fn{k}) = v; end; LCc(ic).name = 'Curb strike 2.5 g vertical + 2.0 g lateral inboard (one wheel)';
r = msEval(B.Mbase, I5, car5, LCc, opt); msRow('bump 2.5 g + curb 2.5 g vertical', r, r0); RES = add(RES, 'bump2.5+curb2.5', r);
save(fullfile(MS, 'mass_results.mat'), 'RES', 'LCb', 'LCc');
