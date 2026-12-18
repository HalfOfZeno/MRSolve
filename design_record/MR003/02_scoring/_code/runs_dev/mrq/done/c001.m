R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; rd = fullfile(R0, 'runs', '_dev'); F2 = fullfile(rd, 'frame2'); h10 = fullfile(rd, 'hosts10');
load(fullfile(F2, 'r6_inputs.mat')); W_ = load(fullfile(F2, 'r6_final_work.mat')); o = W_.o; M = W_.M; Ms = W_.Ms; sel = W_.sel;
fprintf('pid %d, cores %d, %s\n', feature('getpid'), feature('numcores'), version);
G_ = load(fullfile(F2, 'ie_revG_plenum.mat')); ie = ko5.ie; ie(19).P = G_.PG; n6 = Ms.allNodes;
a_ = [n6.MT(1) n6.MT(3) + 31.75 / 2]; b_ = [n6.PT(1) n6.PT(3) + 25.4 / 2]; sl = (b_(2) - a_(2)) / (b_(1) - a_(1)); zl = @(x) a_(2) + sl * (x - a_(1));
fprintf('envelope line: MH top (X %.1f, Z %.1f) -> rear post top (X %.1f, Z %.1f), slope %.3f\n', a_(1), a_(2), b_(1), b_(2), sl);
for k = [1:7 19 22]
    P_ = ie(k).P; r_ = ie(k).r; if isempty(r_), r_ = 0; end
    gp = zl(P_(:, 1)) - (P_(:, 3) + r_); gm = min(gp);
    fprintf('  %-46s X %5.0f..%5.0f Z %4.0f..%4.0f Y %5.0f..%5.0f | under the line by %6.1f mm\n', ie(k).name(1:min(end, 46)), min(P_(:, 1)) - r_, max(P_(:, 1)) + r_, min(P_(:, 3)) - r_, max(P_(:, 3)) + r_, min(P_(:, 2)) - r_, max(P_(:, 2)) + r_, gm);
end
if isfile(fullfile(h10, 'R06A_solve.txt'))
    tt = readlines(fullfile(h10, 'R06A_solve.txt')); ii = find(startsWith(tt, 'cap 2.8') | startsWith(tt, 'done'));
    for j = ii', fprintf('%s\n', extractBefore(tt(j) + blanks(1), min(strlength(tt(j)) + 1, 200))); if j < numel(tt), fprintf('%s\n', extractBefore(tt(j + 1) + blanks(1), min(strlength(tt(j + 1)) + 1, 200))); end, end
    jj = find(startsWith(strtrim(tt), 'rear actuation')); if numel(jj) > 1, fprintf('%s\n', extractBefore(tt(jj(2)) + blanks(1), min(strlength(tt(jj(2))) + 1, 1000))); end
end
% how bfeStrength applies the chain load
ts = readlines(fullfile(F2, 'bfeStrength.m')); ii = find(contains(ts, 'chain'));
for j = ii(1:min(end, 24))', s2 = strtrim(ts(j)); if strlength(s2) > 330, s2 = extractBefore(s2, 330) + ' ...'; end, fprintf('%3d: %s\n', j, s2); end
