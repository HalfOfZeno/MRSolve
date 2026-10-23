function h = structHash(s)
%STRUCTHASH Short hex string identifying the CONTENT of a struct (or any
% jsonencode-able value). Same content -> same hash, so it can key a cache.
% Doubles are hashed at full precision (jsonencode keeps 15-17 digits).
txt = jsonencode(s);
md = java.security.MessageDigest.getInstance('MD5');
md.update(uint8(txt));
h = lower(reshape(dec2hex(typecast(md.digest(), 'uint8'))', 1, []));
h = h(1:16);
end
