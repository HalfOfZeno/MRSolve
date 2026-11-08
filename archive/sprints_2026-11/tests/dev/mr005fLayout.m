function p = mr005fLayout()
%MR005FLAYOUT (MR005-F) the station file every MR005-F script uses: reports/MR005F/MR005F_layout.mat once the from-scratch
% stage 1 has picked it, else design A's reports/MR005/MR005_layout.mat
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
p = fullfile(root, 'reports', 'MR005F', 'MR005F_layout.mat');
if ~isfile(p), p = fullfile(root, 'reports', 'MR005', 'MR005_layout.mat'); end
end
