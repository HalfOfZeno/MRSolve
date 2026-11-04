function mr005ParSave(f, R, P, k, fam, info) %#ok<INUSD>
%MR005PARSAVE save() from inside a parfor body (4 Nov 2026; a function file so the workers can call it).
save(f, 'R', 'P', 'k', 'fam', 'info');
end
