"""OptimumLap .OLTra track parser (reverse-engineered, validated against the
metadata OptimumLap stores in the same file).

Layout (.NET BinaryWriter, little-endian; strings are 7-bit-length-prefixed):
  byte 0x01, string version ("1.0.4"/"1.0.5"), string created, string modified,
  string GUID, string name, string "Open Circuit"/"Closed Circuit",
  string "Forward Direction"/..., string circuit kind, then a few version-
  dependent bytes / strings (country, city, elevation...), then THREE blocks
      int32 N, N x float64      (segment lengths)
      int32 N, N x float64      (corner radius; 0 = straight)
      int32 N, N x float64      (direction: +1 / -1 / 0)
  and (v1.0.5 only) a list of named statistics, each:
      string key, string key, string label, string unit-class, string
      "True"/"False", 2 bytes, float64 value.
The three blocks are located robustly by searching for an int32 N whose
copies sit exactly 8N+4 and 16N+8 bytes later, so header variations do not
matter.

Units: OptimumLap stores SI (metres) internally - verified against the stored
totallength and the event lap lengths (see validate()).
Direction sign: +1 / -1. OptimumLap's convention (Right=+1 or Left=+1) is
not stated in the file; we determine it from percentleft/percentright where
present (v1.0.5) and otherwise assume the same convention. Curvature output
here is kappa = dir_sign * dirconv / R with + = LEFT.
"""
import struct, sys, json, re
import numpy as np


def _str(b, o):
    n = 0; shift = 0
    while True:
        c = b[o]; o += 1
        n |= (c & 0x7F) << shift; shift += 7
        if c < 0x80:
            break
    return b[o:o + n].decode('latin-1'), o + n


def parse(path):
    b = open(path, 'rb').read()
    hdr = {}
    o = 1
    keys = ['version', 'created', 'modified', 'guid', 'name', 'config', 'direction', 'kind']
    for k in keys:
        hdr[k], o = _str(b, o)
    # locate the three arrays
    found = None
    for p in range(o, len(b) - 4):
        N = struct.unpack_from('<i', b, p)[0]
        if 1 <= N < 200000:
            p2 = p + 4 + 8 * N; p3 = p2 + 4 + 8 * N
            if p3 + 4 + 8 * N <= len(b) and struct.unpack_from('<i', b, p2)[0] == N and struct.unpack_from('<i', b, p3)[0] == N:
                found = (p, N); break
    if found is None:
        raise ValueError('no segment arrays found in ' + path)
    p, N = found
    L = np.frombuffer(b, '<f8', N, p + 4).copy()
    R = np.frombuffer(b, '<f8', N, p + 8 + 8 * N).copy()
    D = np.frombuffer(b, '<f8', N, p + 12 + 16 * N).copy()
    # strings between header and arrays (country/city etc.)
    mid = b[o:p]
    hdr['header_extra_strings'] = [m.group().decode() for m in re.finditer(rb'[A-Za-z][ -~]{2,}', mid)]
    # metadata
    meta = {}
    q = p + 12 + 24 * N
    tail = b[q:]
    for m in re.finditer(rb'(True|False)', tail):
        # walk back to find key: pattern key,key,label,unit,bool
        pass
    # forward parse of the statistics list
    try:
        q2 = q
        # skip to first printable length-prefixed key
        while q2 < len(b) and not (1 <= b[q2] <= 40 and q2 + 1 < len(b) and 97 <= b[q2 + 1] <= 122):
            q2 += 1
        while q2 < len(b) - 10:
            k1, q2 = _str(b, q2); k2, q2 = _str(b, q2); lab, q2 = _str(b, q2); unit, q2 = _str(b, q2); flag, q2 = _str(b, q2)
            if k1 != k2 or flag not in ('True', 'False'):
                break
            val = struct.unpack_from('<d', b, q2 + 2)[0]; q2 += 10
            meta[k1] = {'label': lab, 'unit': unit, 'value': val}
    except Exception:
        pass
    return {'header': hdr, 'n_seg': N, 'lengths': L, 'radii': R, 'dir': D, 'meta': meta, 'offset': p}


def kappa_segments(t, dirconv=+1):
    k = np.zeros_like(t['radii'])
    nz = t['radii'] > 0
    k[nz] = dirconv * t['dir'][nz] / t['radii'][nz]
    return k


def validate(t):
    """compare parsed arrays with the stored statistics; returns dict"""
    L, R, D = t['lengths'], t['radii'], t['dir']
    tot = L.sum(); corner = R > 0
    res = {'sum_lengths': tot, 'n_seg': int(t['n_seg']),
           'min_radius': float(R[corner].min()) if corner.any() else None,
           'longest_straight_seg': float(L[~corner].max()) if (~corner).any() else 0.0,
           'dir_values': sorted(set(np.round(D, 6).tolist())),
           'dir_zero_iff_straight': bool(np.all((D == 0) == (R == 0)))}
    m = t['meta']
    chk = {}
    def cmp(key, val):
        if key in m:
            ref = m[key]['value']; chk[key] = {'stored': ref, 'parsed': val, 'ok': bool(abs(ref - val) <= 1e-6 * max(1, abs(ref)) + 1e-6)}
    cmp('totallength', tot)
    if corner.any():
        cmp('mincornerradius', R[corner].min())
        cmp('averagecornerradius', R[corner].mean())
    # percent by length
    pl = L[D > 0].sum() / tot; pr = L[D < 0].sum() / tot; ps = L[D == 0].sum() / tot
    cmp('percentstraight', ps)
    if 'percentleft' in m:
        a = abs(m['percentleft']['value'] - pl) + abs(m['percentright']['value'] - pr)
        bb = abs(m['percentleft']['value'] - pr) + abs(m['percentright']['value'] - pl)
        res['dir_plus_is'] = 'left' if a < bb else 'right'
        chk['percentleft/right'] = {'stored': [m['percentleft']['value'], m['percentright']['value']],
                                    'parsed(+1=left)': [pl, pr], 'ok': bool(min(a, bb) < 1e-6)}
    # longest straight may merge consecutive straight segments
    run = 0; best = 0
    for Li, Ri in zip(L, R):
        run = run + Li if Ri == 0 else 0; best = max(best, run)
    cmp('longeststraight', float(L[~corner].max()) if (~corner).any() else 0.0)   # OptimumLap: longest SINGLE straight segment
    res['longest_straight_run'] = best
    res['checks'] = chk
    res['all_ok'] = all(c['ok'] for c in chk.values()) if chk else None
    return res


if __name__ == '__main__':
    for f in sys.argv[1:]:
        t = parse(f)
        v = validate(t)
        print(json.dumps({'file': f, 'header': t['header'], 'validation': v}, indent=1, default=float))
