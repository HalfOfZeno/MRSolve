% b010: why S2E collapses and S2C does not: floor ClA / xcp over ride height; car ride heights at speed
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body';
hFv = [10 20 30 35 40 50]; hRv = [20 30 40 45 50 60];
for q = [3 5]
    fl = R9(q).rec.floor; [HR_, HF_] = meshgrid(hRv, hFv); [Lg, ~, Xg] = aeroFloor(fl, HF_, HR_);
    fprintf('%s: floor ClA rows hF %s, cols hR %s\n', R9(q).name, mat2str(hFv), mat2str(hRv)); disp(round(Lg, 3)); fprintf('xcp:\n'); disp(round(Xg, 3));
    m = R9(q).S; 
end
% ride heights of the scored car at speed: aero_converged on the S2C car
[c, rec] = bodyBuildCar(car0, info0, L{3, 2});
try
    c2 = carDerive(c); fprintf('aero_converged help: %s\n', strtrim(evalc('help aero_converged')));
catch e, fprintf('carDerive: %s\n', e.message); end
