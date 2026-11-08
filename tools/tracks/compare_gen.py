"""Real-vs-generated course statistics for the FS 2027 recalibration of
track/generateRuleTrack.m (Python port: gen_rule_track.py in this folder).

python3 -I compare_gen.py [--n 60] [--seeds 1000,5000,9000] [--ruleset FS2027|FSAE-legacy] [--lib <data/tracks>]

Real pool: tier A/B CENTRELINE courses of index.csv (racing-line variants and
tier X excluded); autocross = the autocross-discipline courses plus FSG 2023
(use_as = both) run OPEN from a standing start. Statistics: trackstats.py
(straight R >= 60 m, corner = same-sign run > 3 m with >= 15 deg turn,
hairpin >= 135 deg, apex R from the 3 m moving average), speed = proxy B.
Writes gen_vs_real_<ruleset>.csv (one row per event x metric) beside this file.
"""
import os, sys, csv, json, argparse
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import trackstats as TS, gen_rule_track as G

DEF_LIB = os.path.join(HERE, '..', '..', '..', 'trackpkg', 'data', 'tracks')


def load_track(path, closed, as_open=False):
    A = np.genfromtxt(path, delimiter=',', names=True)
    s = A['s_m']; k = A['kappa_1pm']; x = A['x_m']; y = A['y_m']
    L = s[-1] + (s[1] - s[0]) if closed else s[-1]
    tr = {'s': s, 'kappa': k, 'L': L, 'closed': closed}
    if closed and as_open:
        tr = {'s': np.append(s, L), 'kappa': np.append(k, k[0]), 'L': L, 'closed': False}
        x = np.append(x, x[0]); y = np.append(y, y[0])
    return tr, (x, y)


def course_stats(tr, xy):
    st, F, sp = TS.summarize(tr, xy)
    sig = F['sig']
    hp = [c for c in sig if abs(c['turn_deg']) >= 135]
    st['hairpin_share'] = len(hp) / max(len(sig), 1)
    st['hairpins_per_km'] = 1000 * len(hp) / tr['L']
    corners = [(c['apex_R'], abs(c['turn_deg'])) for c in sig]
    return st, corners


def real_pool(lib):
    idx = list(csv.DictReader(open(os.path.join(lib, 'index.csv'))))
    out = {'autocross': [], 'endurance': []}
    for r in idx:
        if r['ensemble_tier'] not in ('A', 'B') or r['variant'] != 'centreline': continue
        closed = r['closed'] == 'True'
        for ev in ('autocross', 'endurance'):
            if r['use_as'] not in (ev, 'both'): continue
            tr, xy = load_track(os.path.join(lib, r['csv']), closed, as_open=(ev == 'autocross'))
            st, cs = course_stats(tr, xy)
            out[ev].append({'slug': r['slug'], 'tier': r['ensemble_tier'], 'st': st, 'corners': cs})
    return out


METRICS = ['length_m', 'pct_straight', 'corners_per_km', 'hairpin_share', 'hairpins_per_km', 'R_p10_m', 'R_p50_m', 'R_p90_m',
           'longest_straight_m', 'straight_p50_m', 'n_slaloms', 'vavg_proxyB_mps', 'turn_abs_p50_deg', 'turn_abs_p90_deg', 'total_abs_turn_deg_per_km', 'n_straights_ge10m']


def pctl(a, q):
    a = np.asarray([v for v in a if v == v], float)
    return float(np.percentile(a, q)) if len(a) else float('nan')


def summarize(rows, key):
    v = [r['st'][key] for r in rows]
    return pctl(v, 10), pctl(v, 50), pctl(v, 90)


def pooled(rows):
    c = np.array([x for r in rows for x in r['corners']])
    hp = c[c[:, 1] >= 135]
    return {'n_corners': len(c), 'hairpin_share_pooled': len(hp) / len(c),
            'hp_R_p10': pctl(hp[:, 0], 10), 'hp_R_p50': pctl(hp[:, 0], 50), 'hp_R_p90': pctl(hp[:, 0], 90),
            'hp_turn_p50': pctl(hp[:, 1], 50), 'all_R_p10': pctl(c[:, 0], 10), 'all_R_p50': pctl(c[:, 0], 50), 'all_R_p90': pctl(c[:, 0], 90)}


def gen_pool(event, n, seeds, ruleset, **kw):
    rows = []; fails = 0; rule_viol = []
    for s0 in seeds:
        for k in range(n):
            t = G.generate(event, s0 + k, ruleset=ruleset, **kw)
            if t is None: fails += 1; continue
            st, cs = course_stats(t, (t['x'], t['y']))
            st['n_slaloms_gen'] = sum(1 for f in t['features'] if f[0] == 'slalom')
            st['n_hairpins_gen'] = sum(1 for f in t['features'] if f[0] == 'hairpin')
            v = G.rule_violations(t, event, ruleset)
            if v: rule_viol.append((s0 + k, v))
            rows.append({'slug': 'seed%d' % (s0 + k), 'st': st, 'corners': cs, 'sev': t['severity']})
    return rows, fails, rule_viol


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=60); ap.add_argument('--seeds', default='1000,5000,9000')
    ap.add_argument('--ruleset', default='FS2027'); ap.add_argument('--lib', default=DEF_LIB)
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    seeds = [int(x) for x in a.seeds.split(',')]
    real = real_pool(a.lib)
    lines = []; table = []
    for ev in ('autocross', 'endurance'):
        R = real[ev]
        gen, fails, viol = gen_pool(ev, a.n, seeds, a.ruleset)
        lines.append('\n=== %s: real %d courses (%s); generated %d (%d failed), ruleset %s; FS2027 rule violations in %d courses'
                     % (ev, len(R), ','.join(r['slug'] for r in R), len(gen), fails, a.ruleset, len(viol)))
        lines.append('%-20s %26s %26s %8s' % ('metric', 'real p10 / p50 / p90', 'gen p10 / p50 / p90', 'gen-in?'))
        for m in METRICS + ['n_slaloms_gen']:
            rk = 'n_slaloms' if m == 'n_slaloms_gen' else m
            r = summarize(R, rk); g = summarize(gen, m)
            inside = r[0] - 1e-9 <= g[1] <= r[2] + 1e-9
            lines.append('%-20s %8.2f %8.2f %8.2f   %8.2f %8.2f %8.2f   %s' % (m, *r, *g, 'yes' if inside else 'NO'))
            table.append({'event': ev, 'metric': m, 'real_p10': r[0], 'real_p50': r[1], 'real_p90': r[2], 'gen_p10': g[0], 'gen_p50': g[1], 'gen_p90': g[2], 'gen_median_inside_real_p10_p90': inside})
        pr, pg = pooled(R), pooled(gen)
        lines.append('pooled corners  real: ' + json.dumps({k: round(v, 3) for k, v in pr.items()}))
        lines.append('pooled corners  gen : ' + json.dumps({k: round(v, 3) for k, v in pg.items()}))
        for k in pr:
            table.append({'event': ev, 'metric': 'pooled_' + k, 'real_p50': pr[k], 'gen_p50': pg[k]})
        if viol: lines.append('violations (first 5): %s' % viol[:5])
    print('\n'.join(lines))
    out = a.out or os.path.join(HERE, 'gen_vs_real_%s.csv' % a.ruleset)
    keys = ['event', 'metric', 'real_p10', 'real_p50', 'real_p90', 'gen_p10', 'gen_p50', 'gen_p90', 'gen_median_inside_real_p10_p90']
    with open(out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, keys); w.writeheader()
        for r in table: w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})


if __name__ == '__main__':
    main()
