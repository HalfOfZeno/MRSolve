function t = slFileTime(file)
%SLFILETIME Last-modified time of a file in seconds since 1970-01-01 UTC (same scale as slNow's unix_s).
%
%   t = slFileTime(file)    NaN when the file does not exist
%
% Used by the worker's staleness check (heartbeat and liveness files). java.io.File.lastModified is epoch
% milliseconds, independent of the machine's time zone.
if ~isfile(file)
    t = NaN; return
end
t = double(java.io.File(file).lastModified()) / 1000;
end
