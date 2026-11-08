function file = runRecordWrite(runDir, rec)
%RUNRECORDWRITE Write a run record to <runDir>/run.json, atomically (slJsonWrite: temp file + rename).
%
%   file = runRecordWrite(runDir, rec)
%
% The record is checked first (runRecordValidate): a malformed record is an ERROR and is never written, so every
% run.json on disk parses and has the schema. Readers (jobStatus, the dashboard) can read it at any moment.
runRecordValidate(rec);
file = slJsonWrite(fullfile(runDir, 'run.json'), rec);
end
