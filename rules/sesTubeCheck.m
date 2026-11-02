function T = sesTubeCheck(tubes)
%SESTUBECHECK FSAE 2027 F.3.4.1 minimum steel-tube requirements, the way the
% SES (2026 Steel Tube SES v1.3, sheet "F.3.5-6 Steel Tube") checks them: a
% tube must meet ALL FOUR minima of its Size - second moment of area I,
% cross-sectional area A, outside diameter, wall thickness.
%   T = sesTubeCheck()          the team's four profiles (MR002E weldment library)
%   T = sesTubeCheck(tubes)     struct array: size ('A'..'D'), od, wall (mm), profile
%   T(k).worst  min over the four (actual/required - 1): >= 0 passes
% Size use (F.3.2.1): A Front Hoop, Main Hoop, shoulder-harness bar; B front
% bulkhead, FH braces, SIS, MH braces, harness attachment; C bulkhead
% support, MH brace supports, structural tubing; D bent upper SIS.
req = struct('A', [11320 173 25.0 2.0], 'B', [8509 114 25.0 1.2], 'C', [6695 91 25.0 1.2], 'D', [18015 126 35.0 1.2]);
if nargin < 1 || isempty(tubes)
    tubes = struct('size', {'A', 'B', 'C', 'D'}, 'od', {25, 25.4, 25.4, 35}, 'wall', {2.5, 1.6, 1.24, 1.2}, ...
        'profile', {'25 x 2.5', '25.4 x 1.6', '25.4 x 1.24', '35 x 1.2'});
end
T = struct('size', {}, 'profile', {}, 'I', {}, 'A', {}, 'worst', {}, 'note', {});
for k = 1:numel(tubes)
    D = tubes(k).od; t = tubes(k).wall; d = D - 2 * t;
    I = pi / 64 * (D^4 - d^4); A = pi / 4 * (D^2 - d^2);
    q = req.(tubes(k).size); act = [I A D t];
    ratio = act ./ q - 1;
    T(end+1) = struct('size', tubes(k).size, 'profile', tubes(k).profile, 'I', I, 'A', A, 'worst', min(ratio), ... %#ok<AGROW>
        'note', sprintf('I %.0f/%.0f mm4, A %.1f/%.0f mm2, OD %.2f/%.1f, t %.2f/%.1f', I, q(1), A, q(2), D, q(3), t, q(4)));
end
end
