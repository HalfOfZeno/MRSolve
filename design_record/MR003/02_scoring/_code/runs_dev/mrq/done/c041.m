root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
Qc = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
disp(fieldnames(car)');
fn = fieldnames(car); for k = 1:numel(fn), v = car.(fn{k}); if isstruct(v), f2 = fieldnames(v); fprintf('%s: %s\n', fn{k}, strjoin(f2(1:min(end,40))', ' ')); end, end
files = {'chassis\frameStations.m','chassis\optimizeFrameLayout.m','rules\checkFrameRules.m','chassis\layoutEnvelope.m'};
pat = {'gE','Percy','firewall','seat back','seatBack','engineShift','backLine','dMH'};
for f = 1:numel(files)
    p = fullfile(root, files{f}); if ~isfile(p), fprintf('missing %s\n', p); continue, end
    L = readlines(p); fprintf('\n=== %s (%d lines)\n', files{f}, numel(L)); n = 0;
    for i = 1:numel(L)
        s = L(i); hit = false; for q = 1:numel(pat), if contains(s, pat{q}), hit = true; end, end
        if hit && n < 70, fprintf('%4d: %s\n', i, extractBefore(s + repmat(' ',1,1), min(strlength(s)+1, 230))); n = n + 1; end
    end
end
