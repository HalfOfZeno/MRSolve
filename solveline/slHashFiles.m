function [h, manifest] = slHashFiles(files, baseRoot)
%SLHASHFILES Content hash of a set of files: what the stage cache and the spec hash key on.
%
%   [h, manifest] = slHashFiles(files, baseRoot)
%     files     cellstr of absolute file paths (duplicates are removed)
%     baseRoot  folder the recorded paths are made relative to (files outside it keep their absolute path)
%     h         16-character lower-case hex (first 64 bits of an MD5 over the sorted "relpath <TAB> file md5" lines)
%     manifest  struct array .path (relative, '/' separators), .md5 (32 hex), .bytes
%
% CONTRACT
%   - Depends only on the relative paths and the file CONTENTS: not on dates, the machine or the checkout location.
%   - Line endings are normalised for text files (.m .txt .csv .json .md .tsv: every CR byte is dropped), so a CRLF
%     checkout and an LF checkout hash the same. Other files (.mat, .mex*, images) are hashed byte for byte.
%   - A missing file is an ERROR (MRSolve:hash:missing).
if ischar(files), files = {files}; end
files = unique(files(:)');
rel = cell(size(files));
for k = 1:numel(files)
    if ~isfile(files{k})
        error('MRSolve:hash:missing', 'slHashFiles: file not found: %s', files{k});
    end
    rel{k} = relPath(files{k}, baseRoot);
end
[rel, order] = sort(rel);
files = files(order);
textExt = {'.m', '.txt', '.csv', '.json', '.md', '.tsv'};
md = java.security.MessageDigest.getInstance('MD5');
manifest = struct('path', rel, 'md5', '', 'bytes', 0);
for k = 1:numel(files)
    b = java.nio.file.Files.readAllBytes(java.io.File(files{k}).toPath());
    if isempty(b), b = uint8([]); else, b = typecast(b(:), 'uint8'); end
    [~, ~, ext] = fileparts(files{k});
    if any(strcmpi(ext, textExt)), b(b == 13) = []; end
    fm = java.security.MessageDigest.getInstance('MD5');
    if ~isempty(b), fm.update(b); end
    fh = lower(reshape(dec2hex(typecast(fm.digest(), 'uint8'))', 1, []));
    manifest(k).md5 = fh;
    manifest(k).bytes = numel(b);
    md.update(uint8(sprintf('%s\t%s\n', rel{k}, fh)));
end
h = lower(reshape(dec2hex(typecast(md.digest(), 'uint8'))', 1, []));
h = h(1:16);
end

function r = relPath(f, base)
f = strrep(f, '\', '/'); base = strrep(base, '\', '/');
if ~isempty(base) && ~endsWith(base, '/'), base = [base '/']; end
if ~isempty(base) && startsWith(lower(f), lower(base))   % Windows paths are case-insensitive
    r = f(numel(base) + 1:end);
else
    r = f;
end
end
