function h11_patch()
%H11_PATCH Build runs/_dev/hosts11/evaluateActuationR.m = the hosts10 file (unchanged text) + the real-frame rows of
% rows_block_hosts11.txt, the row names of rows_names_hosts11.txt and the helper of rows_tail_hosts11.txt (19 Nov 2026).
root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; H11 = fullfile(root, 'runs', '_dev', 'hosts11'); crlf = sprintf('\r\n');
src = strrep(fileread(fullfile(root, 'runs', '_dev', 'hosts10', 'evaluateActuationR.m')), crlf, newline);
blk = strrep(fileread(fullfile(H11, 'rows_block_hosts11.txt')), crlf, newline); tl = strrep(fileread(fullfile(H11, 'rows_tail_hosts11.txt')), crlf, newline);
nmb = strrep(fileread(fullfile(H11, 'rows_names_hosts11.txt')), crlf, newline);
src = repl1(src, 'function [d, g] = evaluateActuationR(c, rp)', 'function [d, g, rowNames] = evaluateActuationR(c, rp)');
a = 'hmA = getfield_or(rp, ''hostModel'', []); hN = struct();';
src = repl1(src, a, [a newline '% hosts11 (19 Nov 2026): rp.realFrame (mr003RealFrame) puts the host rows and the tube rows on the REAL frame r6.1' newline 'RF = getfield_or(rp, ''realFrame'', []); if isstruct(RF), hmA = RF.hm; end']);
a = 'if isstruct(hmA), [hN, hT] = hostNodeModel(c, hmA); ft = hT(:, [1:6 8]); end';
src = repl1(src, a, [a newline 'if isstruct(RF), ft = RF.T; end   % every real tube (the host model only lists the tubes that can host)']);
a = 'g = [sum(~pose.valid)'; src = repl1(src, a, [blk newline a]);
a = ['     plr];' newline]; src = repl1(src, a, ['     plr' newline '     gRF];' newline]);
a = 'g(isnan(g) | g == inf) = 1e3; g(g == -inf) = -1e3;   % 17 Nov 2026: never NaN / inf (lexOptimize SQP)';
src = repl1(src, a, [a newline nmb]);
src = [src newline tl];
fid = fopen(fullfile(H11, 'evaluateActuationR.m'), 'w'); fwrite(fid, src); fclose(fid);
end

function s = repl1(s, a, b)
n = numel(strfind(s, a)); assert(n == 1, 'anchor found %d times: %s', n, a(1:min(end, 60))); s = strrep(s, a, b);
end
