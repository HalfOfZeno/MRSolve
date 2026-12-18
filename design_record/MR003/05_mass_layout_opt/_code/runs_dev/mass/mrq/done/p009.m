C3 = ko5.cloud; bs = {'EA (right)', [1200.3 -185.7 371.3], -1, [1218.1 386; 1218.1 300]; 'EB (left)', [1207.6 177.3 377.8], 1, [1218.1 386; 1218.1 300]};
for k = 1:2, P0 = bs{k, 2}; sg = bs{k, 3}; d = C3(:, [1 3]) - P0([1 3]); r = hypot(d(:, 1), d(:, 2)); a = atan2d(d(:, 2), d(:, 1)); o = sg * (C3(:, 2) - P0(2));   % o > 0: outboard of the boss face
    fprintf('%s: outboard reach (mm beyond the boss face; -- = no points) by direction (deg from +X toward +Z) and radius band; M8 dir %.0f deg, ME dir %.0f deg\n', bs{k, 1}, atan2d(bs{k, 4}(1, 2) - P0(3), bs{k, 4}(1, 1) - P0(1)), atan2d(bs{k, 4}(2, 2) - P0(3), bs{k, 4}(2, 1) - P0(1)));
    rb = [0 12; 12 20; 20 30; 30 40; 40 52; 52 65; 65 80]; fprintf('   dir  '); fprintf(' r%2d-%2d', rb'); fprintf('\n');
    for ad = -180:20:160, fprintf('  %4d  ', ad); for q = 1:size(rb, 1), m = a >= ad & a < ad + 20 & r >= rb(q, 1) & r < rb(q, 2) & o > -40; if any(m), fprintf(' %6.1f', max(o(m))); else, fprintf('     --'); end, end; fprintf('\n'); end
end
