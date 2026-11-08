function [iso, unix_s] = slNow()
%SLNOW Current time for MRSolve run records and job files.
%
%   [iso, unix_s] = slNow()
%     iso     char, ISO 8601 in UTC with milliseconds, e.g. '2026-11-08T14:30:12.345Z'
%     unix_s  double, seconds since 1970-01-01 00:00 UTC (the number the staleness checks compare)
%
% UTC everywhere, so records written on machines in different time zones (or across a DST change) compare correctly.
t = datetime('now', 'TimeZone', 'UTC');
iso = char(t, 'yyyy-MM-dd''T''HH:mm:ss.SSS''Z''');
unix_s = posixtime(t);
end
