cp = ED.cp; C3 = ko5.cloud; in = isinterior(cp.pg0, C3(:, 1), C3(:, 3)) & C3(:, 2) > 74.5; P = C3(in, :); fprintf('%d engine points inside the CP outline with Y > 74.5\n', size(P, 1));
dE = hypot(P(:, 1) - cp.EC(1), P(:, 3) - cp.EC(2)); dL = hypot(P(:, 1) - cp.EL(1), P(:, 3) - cp.EL(2));
[~, o] = sort(P(:, 2), 'descend'); P = P(o, :); dE = dE(o); dL = dL(o); n = min(40, size(P, 1)); fprintf('   X %7.1f Y %6.1f Z %6.1f  rEC %5.1f rEL %5.1f\n', [P(1:n, :) dE(1:n) dL(1:n)]');
% polar map about the EC axis, left side: max Y by direction / radius
d = C3(:, [1 3]) - cp.EC; r = hypot(d(:, 1), d(:, 2)); a = atan2d(d(:, 2), d(:, 1)); rb = [0 10; 10 14.5; 14.5 17; 17 20; 20 24; 24 30; 30 40];
fprintf('EC left: max Y by direction and radius band\n   dir  '); fprintf(' r%2.0f-%2.0f', rb'); fprintf('\n');
for ad = -180:30:150, fprintf('  %4d  ', ad); for q = 1:size(rb, 1), m = a >= ad & a < ad + 30 & r >= rb(q, 1) & r < rb(q, 2) & C3(:, 2) > 40; if any(m), fprintf(' %6.1f', max(C3(m, 2))); else, fprintf('     --'); end, end; fprintf('\n'); end
d = C3(:, [1 3]) - cp.EL; r = hypot(d(:, 1), d(:, 2)); a = atan2d(d(:, 2), d(:, 1));
fprintf('EL left: max Y by direction and radius band\n');
for ad = -180:30:150, fprintf('  %4d  ', ad); for q = 1:size(rb, 1), m = a >= ad & a < ad + 30 & r >= rb(q, 1) & r < rb(q, 2) & C3(:, 2) > 40; if any(m), fprintf(' %6.1f', max(C3(m, 2))); else, fprintf('     --'); end, end; fprintf('\n'); end
