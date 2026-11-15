function x = truncnormSample(d, u)
%TRUNCNORMSAMPLE Map uniform draws u (any size, in [0 1]) onto a factor distribution by its inverse CDF (15 Nov 2026).
%
%   x = truncnormSample(d, u)
%     d   .dist 'truncnormal' (.mean .sd .lo .hi)  |  'uniform' (.lo .hi)
%     u   uniform draws, e.g. rand(RandStream('mt19937ar', 'Seed', 1), N, 1)
%
% WHY INVERSE CDF. A truncated normal is the normal restricted to [lo hi] and renormalised. Mapping u onto
% [Phi(a), Phi(b)] and back through Phi^-1 samples it exactly, with no rejection loop and no Statistics Toolbox,
% and one u always gives the same x (reproducible from the seed). a = (lo - mean)/sd, b = (hi - mean)/sd.
% Phi(z) = erfc(-z/sqrt 2)/2 and Phi^-1(p) = -sqrt(2) erfcinv(2p): the erfc forms keep precision in the tails.
switch lower(char(d.dist))
    case 'truncnormal'
        if ~(d.sd > 0) || ~(d.hi > d.lo), error('truncnormSample:params', 'truncnormal needs sd > 0 and hi > lo.'); end
        Pa = 0.5 * erfc(-(d.lo - d.mean) / (d.sd * sqrt(2)));
        Pb = 0.5 * erfc(-(d.hi - d.mean) / (d.sd * sqrt(2)));
        p = Pa + u .* (Pb - Pa);
        x = d.mean - sqrt(2) * d.sd .* erfcinv(2 * p);
        x = min(max(x, d.lo), d.hi);                 % round-off at p = Pa / Pb
    case 'uniform'
        if ~(d.hi > d.lo), error('truncnormSample:params', 'uniform needs hi > lo.'); end
        x = d.lo + u .* (d.hi - d.lo);
    otherwise
        error('truncnormSample:dist', 'Unknown distribution ''%s'' (truncnormal | uniform).', d.dist);
end
end
