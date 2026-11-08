function file = slJsonWrite(file, value)
%SLJSONWRITE Write value to file as pretty-printed UTF-8 JSON, atomically (temp file in the same folder + rename).
%
%   file = slJsonWrite(file, value)
%
% CONTRACT
%   - A concurrent reader (jobStatus from an MCP call, another worker) sees the previous complete file or the new
%     complete file, never a partial one. The temp name is '<file>.<8 hex>.tmp', which no MRSolve glob matches.
%   - The folder is created if missing. value must be jsonencode-able (structs, cells, numbers, text, logicals);
%     NaN and Inf are written as null (jsonencode's rule), so a reader gets [] for "not available".
%   - Any failure is an ERROR (MRSolve:json:write); the temp file is removed.
txt = jsonencode(value, 'PrettyPrint', true);
folder = fileparts(file);
if ~isempty(folder) && ~isfolder(folder), mkdir(folder); end
tmp = sprintf('%s.%s.tmp', file, slRandHex(8));
fid = fopen(tmp, 'w', 'n', 'UTF-8');
if fid < 0
    error('MRSolve:json:write', 'Cannot open %s for writing.', tmp);
end
try
    fprintf(fid, '%s\n', txt);
    fclose(fid);
catch ME
    fclose(fid);
    if isfile(tmp), delete(tmp); end
    error('MRSolve:json:write', 'Writing %s failed: %s', tmp, ME.message);
end
[ok, why] = slMove(tmp, file, true);
if ~ok
    if isfile(tmp), delete(tmp); end
    error('MRSolve:json:write', 'Could not move %s over %s (%s).', tmp, file, why);
end
end
