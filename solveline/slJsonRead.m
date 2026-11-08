function value = slJsonRead(file)
%SLJSONREAD Read a JSON file written by slJsonWrite (jsondecode of its UTF-8 text).
%
%   value = slJsonRead(file)
%
% CONTRACT
%   - A missing file is an ERROR (MRSolve:json:missing): callers that expect absence test isfile first.
%   - A read or decode failure is retried for up to 1 s (20 x 50 ms): on Windows a file being replaced at that instant
%     can be briefly unreadable. After that it is an ERROR (MRSolve:json:read) naming the file.
%   - jsondecode conventions apply: arrays of same-key objects -> struct arrays, string arrays -> cellstr columns,
%     null -> []. runRecordRead / jobStatus normalise the fields they rely on.
if ~isfile(file)
    error('MRSolve:json:missing', 'No such file: %s', file);
end
nTry = 20;
for attempt = 1:nTry
    try
        fid = fopen(file, 'r', 'n', 'UTF-8');
        if fid < 0, error('MRSolve:json:open', 'cannot open'); end
        txt = fread(fid, Inf, '*char')';
        fclose(fid);
        value = jsondecode(txt);
        return
    catch ME
        if attempt == nTry
            error('MRSolve:json:read', 'Cannot read JSON %s: %s', file, ME.message);
        end
        pause(0.05);
    end
end
end
