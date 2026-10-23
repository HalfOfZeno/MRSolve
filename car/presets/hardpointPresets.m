function [names, loaders] = hardpointPresets()
%HARDPOINTPRESETS Named hardpoint sets the app can switch between.
%   [names, loaders] = hardpointPresets();  [hpF, hpR] = loaders{k}();
names = {'NewChassis v6 (Round 9g, default)', 'Placeholder 2026-09 (legacy, fails V.1.2 / V.3.1.1)'};
loaders = {@() deal(frontHardpoints(), rearHardpoints()), ...
           @() deal(placeholderFrontHardpoints(), placeholderRearHardpoints())};
end
