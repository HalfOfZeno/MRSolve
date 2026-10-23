% dev_design_aero: aero design targets from the solver (24 Oct 2026)
warning('off', 'all'); out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24'); if ~isfolder(out), mkdir(out); end
car = carDefault(); car = carDerive(car);
t0 = tic; D = designAero(car); fprintf('designAero %.0fs\n', toc(t0));
fprintf('%s\n', D.lines{:});
disp('ClA | points per L/D'); disp([D.ClA' D.points]);
disp('CoP | points | balance | drift'); disp([D.CoP' D.pointsCoP' D.balanceCoP' D.balanceDriftCoP']);
if isfield(D, 'pointsGripLo'), disp('ClA | pts gripLo | pts gripHi'); disp([D.ClA' D.pointsGripLo D.pointsGripHi]); end
save(fullfile(out, 'aero_design.mat'), 'D');
disp('DONE');
