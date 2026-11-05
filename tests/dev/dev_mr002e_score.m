warning('off','all'); c = carMR002Eref(); t0 = tic;
p1 = mr005fScore(c); fprintf('MR002E own aero (ClA 4.55): %.2f FS pts (%.0f s)\n', p1, toc(t0));
c2 = mr005fAero(c); if isfield(c2, 'derived'), c2 = rmfield(c2, 'derived'); end; p2 = mr005fScore(c2); fprintf('MR002E at ClA 5.45: %.2f FS pts (%.0f s)\n', p2, toc(t0));
S = carMR002Eref(); try, R = checkFrameRules(frameStations(frameBaseMR002E(), struct()), struct()); fprintf('FS 2027 frame rules on MR002E stations: %d of %d rows fail\n', R.nFailed, height(R.table)); disp(R.table(~R.table.pass, :)); catch e, fprintf('rules check failed: %s\n', e.message); end
fprintf('MR002E SCORE DONE %s\n', datestr(now));