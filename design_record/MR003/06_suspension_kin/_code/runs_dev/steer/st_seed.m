% st_seed.m (script; SHADOW runs/_dev/steer; queue job e063) - steering-only re-solve, SEED job: baseline r6.3e metrics, timing, and the rack grid with the TRO fixed.
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m');
v0 = [STB.c0.tie.inner([1 3 2]) STB.c0.tie.outer]; fprintf('v0 = %s\n', mat2str(v0, 7));
st_J = @(m) ((m.ackFL - 70) / 10)^2 + (m.bumpRMS / 0.05)^2 + 0.25 * (max(0, m.tie - 5) / 2)^2;
t0 = tic; [J0, c0_, m0] = st_eval(v0, STB, struct()); te = toc(t0);
pm = @(t, m) fprintf('%-26s J %7.2f | Ack FL %6.1f %% (mean %6.1f) outer %.2f inner %.2f | bump RMS %.3f deg, toe@+30 %+.3f, @-25 %+.3f | tie %.1f deg (off-axis %.0f N) | clr %.2f (%s) | keep-out %.1f (%s) | head r %.1f ear r %.1f | tmpl %+.1f pedal %+.1f | suite rows viol %d (worst %.3g) | sense %+d trail %.1f\n', ...
    t, st_J(m), m.ackFL, m.ackMean, m.outer, m.inner, m.bumpRMS, m.toe30, m.toeM25, m.tie, m.offAxis_N, m.clr, m.clrName, m.ko, m.koName, m.rHead, m.rEar, m.tmpl, m.pedal, m.nViol, m.gWorst, m.steerSense, m.trail);
st_J = @(m) ((m.ackFL - 70) / 10)^2 + (m.bumpRMS / 0.05)^2 + 0.25 * (max(0, m.tie - 5) / 2)^2;
fprintf('one evaluation %.2f s\n', te); pm('BASELINE r6.3e', m0);
[d0, g0] = evaluateCornerR(STB.c0, setfield(STB.rp, 'tieRodAngleMax', 10)); [~, o] = sort(g0, 'descend'); fprintf('baseline suite rows > 0: %d; top g %s\n', nnz(g0 > 1e-6), mat2str(g0(o(1:5))', 4));
GX = [-185 -165 -145 -125.9712 -110]; GZ = [260 285 308.0666 335 360]; R = struct([]);
for ix = 1:numel(GX), for iz = 1:numel(GZ)
    v = v0; v(1) = GX(ix); v(2) = GZ(iz); [~, ~, m] = st_eval(v, STB, struct()); m.rackX = GX(ix); m.rackZ = GZ(iz); R = [R m]; %#ok<AGROW>
    if m.ok, pm(sprintf('grid X %.0f Z %.0f', GX(ix), GZ(iz)), m); else, fprintf('grid X %.0f Z %.0f: solve failed\n', GX(ix), GZ(iz)); end
end, end
save(fullfile(ST, 'st_seed.mat'), 'STB', 'v0', 'm0', 'R', 'GX', 'GZ');
