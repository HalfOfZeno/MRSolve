function C = chainDrive(frontTeeth, rearTeeth, pitch_mm, centreTarget_mm)
%CHAINDRIVE Chain-drive geometry for a sprocket pair (14 Oct 2026): the
% ratio, the link count (rounded UP to an even number for a plain chain,
% no half link) nearest the target centre distance, and the exact centre
% distance that link count gives. Standard chain formulae:
%   L = 2C/p + (N1 + N2)/2 + (N2 - N1)^2 p / (4 pi^2 C)
%   C = p/4 [ (L - (N1+N2)/2) + sqrt((L - (N1+N2)/2)^2 - 2 (N2-N1)^2 / pi^2) ]
%
%   C = chainDrive(frontTeeth, rearTeeth, pitch_mm, centreTarget_mm)
%     C.ratio, C.links, C.centre_mm, C.length_mm, C.wrapFront_deg (chain
%     wrap on the small sprocket; >= 120 deg is the usual minimum),
%     C.pitchDiameter_mm [front rear]
N1 = frontTeeth; N2 = rearTeeth; p = pitch_mm; Ct = centreTarget_mm;
C.ratio = N2 / N1;
L = 2 * Ct / p + (N1 + N2) / 2 + (N2 - N1)^2 * p / (4 * pi^2 * Ct);
C.links = 2 * ceil(L / 2);
A = C.links - (N1 + N2) / 2;
C.centre_mm = p / 4 * (A + sqrt(max(A^2 - 2 * (N2 - N1)^2 / pi^2, 0)));
C.length_mm = C.links * p;
C.pitchDiameter_mm = p ./ sin(pi ./ [N1 N2]);
C.wrapFront_deg = 180 - 2 * asind((C.pitchDiameter_mm(2) - C.pitchDiameter_mm(1)) / (2 * C.centre_mm));
end
