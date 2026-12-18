fprintf('events: %s\n', strjoin(string(ctx.eventNames), ' / '));
fprintf('MAIN %s: Pmax %s | capped %.2f %s | uncapped %.2f %s\n', ctx.TminSource, mat2str(S.pointsCapped.Pmax), S.pointsCapped.total, mat2str(round(S.pointsCapped.perEvent,1)), S.pointsUncapped.total, mat2str(round(S.pointsUncapped.perEvent,1)));
fprintf('STRETCH %s: Pmax %s | capped %.2f %s | uncapped %.2f %s\n', S.stretch.name, mat2str(S.stretch.Pmax), S.stretch.pointsCapped.total, mat2str(round(S.stretch.pointsCapped.perEvent,1)), S.stretch.pointsUncapped.total, mat2str(round(S.stretch.pointsUncapped.perEvent,1)));
if isnumeric(S.times), fprintf('times: %s\n', mat2str(round(S.times(:)',3))); else, disp(S.times); end
fprintf('main Tmin %s | stretch Tmin %s\n', mat2str(ctx.Tmin), mat2str(S.stretch.Tmin));
