function p = msPts(K, kg)
%MSPTS The team's frame points model (frame2/r6_search2_job.m): K in N m/deg, kg = tubes + gussets.
p = 8.8e-3 * (min(K, 1000) - 749) + 5.3e-3 * max(K - 1000, 0) - 1.27 * kg;
end
