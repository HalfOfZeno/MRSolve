function v = refAt(s, sT, ref, Ltr, closed)
%REFAT Reference value at arc position s on an open or closed path.
if closed
    s = mod(s, Ltr);
    v = interp1([sT Ltr], [ref ref(1)], s);
else
    s = min(max(s, sT(1)), sT(end));
    v = interp1(sT, ref, s);
end
end
