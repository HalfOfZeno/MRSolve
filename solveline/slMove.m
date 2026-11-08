function [ok, why] = slMove(src, dst, replace)
%SLMOVE Atomic rename of a file (same volume): the primitive behind job claims, job state changes and atomic writes.
%
%   [ok, why] = slMove(src, dst)            dst must not exist
%   [ok, why] = slMove(src, dst, true)      replace dst atomically if it exists
%
% CONTRACT
%   ok = true, why = ''          moved; readers see either the old or the new file, never a partial one
%   ok = false, why = 'missing'  src no longer exists (another worker claimed / moved it first: a lost race, not an error)
%   ok = false, why = 'exists'   dst exists and replace is false
%   Anything else is an ERROR (MRSolve:move) with the Java message.
% Uses java.nio.file.Files.move with ATOMIC_MOVE. On Windows a file that another process holds open cannot be replaced
% (sharing violation, AccessDeniedException): that is retried for up to 2 s (40 x 50 ms) before it errors.
% src and dst must be on the same volume (all MRSolve job / run folders are under one root).
if nargin < 3, replace = false; end
if ~replace && isfile(dst)
    ok = false; why = 'exists'; return
end
nOpt = 1 + logical(replace);
copyOpts = javaArray('java.nio.file.CopyOption', nOpt);
copyOpts(1) = java.nio.file.StandardCopyOption.ATOMIC_MOVE;
if replace, copyOpts(2) = java.nio.file.StandardCopyOption.REPLACE_EXISTING; end
pSrc = java.io.File(src).toPath();
pDst = java.io.File(dst).toPath();
nTry = 40;
for attempt = 1:nTry
    try
        java.nio.file.Files.move(pSrc, pDst, copyOpts);
        ok = true; why = ''; return
    catch ME
        m = ME.message;
        if contains(m, 'NoSuchFileException')
            ok = false; why = 'missing'; return
        elseif contains(m, 'FileAlreadyExistsException')
            ok = false; why = 'exists'; return
        elseif (contains(m, 'AccessDeniedException') || contains(m, 'FileSystemException')) && attempt < nTry
            pause(0.05);
        else
            error('MRSolve:move', 'Cannot move %s -> %s: %s', src, dst, m);
        end
    end
end
end
