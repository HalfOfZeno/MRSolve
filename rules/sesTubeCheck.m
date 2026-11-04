function T = sesTubeCheck(tubes, ruleset)
%SESTUBECHECK Minimum steel-tube requirements of the primary structure, the way the SES checks them.
% DEFAULT = Formula Student Rules 2027 V1.0, T 3.2.1 Table 2 (MR005, 4 Nov 2026): a tube must meet ALL THREE minima of
% its class - wall thickness t, cross-sectional area A, area moment of inertia I. FS has NO outside-diameter minimum
% and NO "Size D"; any tube with t < 1.2 mm or I < 6695 mm4 is non-structural (T 3.2.5). No rounding tolerance.
%   ruleset 'FSAE2027' = the former FSAE 2027 F.3.4.1 check (2026 Steel Tube SES v1.3, sheet "F.3.5-6 Steel Tube":
%   I, A, OD, t; B area 114 mm2; Size D; 0.1 % rounding in checkFrameRules).
%   T = sesTubeCheck()                    the team's profiles
%   T = sesTubeCheck(tubes)               struct array: size ('A'..'D'), od, wall (mm), profile
%   T = sesTubeCheck(tubes, ruleset)      'FS2027' (default) | 'FSAE2027'
%   T(k).worst  min over the minima of (actual/required - 1): >= 0 passes
% FS T 3.2.1 class use: A main and front hoops, shoulder harness mounting bar; B impact structures, front bulkhead,
% roll hoop bracing, driver's restraint harness attachment; C front bulkhead support, main hoop bracing supports.
% Size 'D' (FSAE bent upper SIS 35 x 1.2) has no FS equivalent: it is checked as class B and a bent / multi-piece member
% needs the T 3.2.6 support tube (same size, at the point of largest deviation, <= 30 deg from its plane).
if nargin < 2 || isempty(ruleset), ruleset = 'FS2027'; end
isFS = ~strcmpi(ruleset, 'FSAE2027');
if isFS   % FS T 3.2.1 Table 2: [I A OD t]; OD 0 = no OD minimum
    req = struct('A', [11320 173 0 2.0], 'B', [8509 119 0 1.2], 'C', [6695 91 0 1.2], 'D', [8509 119 0 1.2]);
else      % FSAE 2027 F.3.4.1
    req = struct('A', [11320 173 25.0 2.0], 'B', [8509 114 25.0 1.2], 'C', [6695 91 25.0 1.2], 'D', [18015 126 35.0 1.2]);
end
if nargin < 1 || isempty(tubes)
    if isFS   % 25.4 x 1.6 (MR002E library) has I 8508.8 < 8509 mm4: FS Table 2 has no rounding -> the buyable 1.000 x 0.065
        tubes = struct('size', {'A', 'B', 'C', 'D'}, 'od', {25, 25.4, 25.4, 35}, 'wall', {2.5, 1.651, 1.24, 1.2}, ...
            'profile', {'25 x 2.5', '25.4 x 1.65 (1.000 x 0.065)', '25.4 x 1.24', '35 x 1.2'});
    else
        tubes = struct('size', {'A', 'B', 'C', 'D'}, 'od', {25, 25.4, 25.4, 35}, 'wall', {2.5, 1.6, 1.24, 1.2}, ...
            'profile', {'25 x 2.5', '25.4 x 1.6', '25.4 x 1.24', '35 x 1.2'});
    end
end
T = struct('size', {}, 'profile', {}, 'I', {}, 'A', {}, 'worst', {}, 'note', {});
for k = 1:numel(tubes)
    D = tubes(k).od; t = tubes(k).wall; d = D - 2 * t;
    I = pi / 64 * (D^4 - d^4); A = pi / 4 * (D^2 - d^2);
    q = req.(tubes(k).size); act = [I A D t];
    use = q > 0;                                         % FS: the OD column is not a requirement
    ratio = act(use) ./ q(use) - 1;
    nt = sprintf('I %.0f/%.0f mm4, A %.1f/%.0f mm2, OD %.2f/%.1f, t %.2f/%.1f', I, q(1), A, q(2), D, q(3), t, q(4));
    if isFS, nt = sprintf('I %.0f/%.0f mm4, A %.1f/%.0f mm2, t %.2f/%.1f (OD %.2f, no FS minimum)', I, q(1), A, q(2), t, q(4), D); end
    if isFS && strcmp(tubes(k).size, 'D'), nt = [nt ' - no FS Size D: checked as B; bent member needs the T 3.2.6 support tube']; end
    T(end+1) = struct('size', tubes(k).size, 'profile', tubes(k).profile, 'I', I, 'A', A, 'worst', min(ratio), ... %#ok<AGROW>
        'note', nt);
end
end
