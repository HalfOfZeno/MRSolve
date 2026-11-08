"""Library statistics, generator comparison and average-speed transfer.
python3 -I analyze.py   (after the build_* scripts)
Writes ../stats.csv, ../generator_stats.csv, ../speed_transfer.csv, ../figs/*.png,
and ../analysis_summary.json (numbers quoted in REPORT.md)."""
import os, sys, json, glob, csv
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import trackstats as TS, gen_rule_track as G

ROOT = os.path.dirname(HERE)
FIG = os.path.join(ROOT, 'figs'); os.makedirs(FIG, exist_ok=True)


def load_csv_track(csvp, closed):
    A = np.genfromtxt(csvp, delimiter=',', names=True)
    s = A['s_m']; k = A['kappa_1pm']
    if closed:
        ds = s[1] - s[0]; L = s[-1] + ds          # uniform mesh
    else:
        L = s[-1]
    tr = {'s': s, 'kappa': k, 'L': L, 'closed': closed}
    xy = (A['x_m'], A['y_m']) if 'x_m' in A.dtype.names else None
    return tr, xy


STAT_KEYS = ['length_m', 'pct_straight', 'pct_corner', 'n_corners', 'n_corners_ex_slalom', 'corners_per_km', 'corners_ex_slalom_per_km',
             'n_hairpins', 'n_tight_R_le_7p5', 'tight_R_le_7p5_per_km', 'R_min_apex_m', 'R_p10_m', 'R_p50_m', 'R_p90_m',
             'turn_abs_p50_deg', 'turn_abs_p90_deg', 'total_abs_turn_deg_per_km', 'longest_straight_m', 'n_straights_ge10m',
             'straight_p50_m', 'straight_p90_m', 'n_slaloms', 'slalom_cones_total', 'slalom_spacing_mean_m', 'slalom_spacing_min_m',
             'slalom_spacing_max_m', 'dkds_rms_1pm2', 'dkds_p90_1pm2', 'dkds_p99_1pm2', 'vavg_proxyA_mps', 'vavg_proxyB_mps',
             'lap_proxyB_s', 'vmax_proxyB_mps', 'vmin_proxyB_mps']


def real_library():
    rows = []; raw = {}
    for jp in sorted(glob.glob(os.path.join(ROOT, 'data/*/*.json'))):
        m = json.load(open(jp))
        csvp = jp[:-5] + '.csv'
        tr, xy = load_csv_track(csvp, m['closed'])
        st, F, sp = TS.summarize(tr, xy)
        rc = m['fs2027_rule_check']
        slug = os.path.basename(jp)[:-5]
        row = {'slug': slug, 'source_dir': os.path.basename(os.path.dirname(jp)), 'name': m['name'], 'year': m['year'],
               'discipline': m['discipline'], 'closed': m['closed'], 'confidence': m['confidence'], 'variant': m.get('variant', 'centreline'),
               'excluded': m.get('excluded', False)}
        row.update({k: st[k] for k in STAT_KEYS})
        row['fs2027_all_checked_pass'] = rc['all_checked_pass']
        row['fs2027_failures'] = ';'.join(k for k, v in rc.items() if isinstance(v, dict) and v.get('pass') is False and k != 'slalom_spacing')
        row['slalom_check_informational'] = {True: 'pass', False: 'fail', None: 'none detected'}[rc['slalom_spacing']['pass']]
        rows.append(row); raw[slug] = (tr, xy, st, F, m)
    return rows, raw


def write_csv(path, rows):
    keys = list(rows[0].keys())
    for r in rows:
        for k in r:
            if k not in keys: keys.append(k)
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 4) if isinstance(v, (float, np.floating)) else v) for k, v in r.items()})


def gen_samples(event, n, severity=0.6, bands='code', calibrate=None, seed0=1000):
    out = []; per_corner = []
    for k in range(n):
        t = G.generate(event, seed0 + k, severity, bands, calibrate)
        if t is None: continue
        st, F, sp = TS.summarize(t, (t['x'], t['y']))
        r = {'event': event, 'severity_req': severity, 'severity_used': t['severity'], 'bands': bands, 'calibrate': calibrate or 'none', 'seed': t['seed_used']}
        r.update({kk: st[kk] for kk in STAT_KEYS})
        types = [f[0] for f in t['features']]
        r['gen_n_hairpin'] = types.count('hairpin'); r['gen_n_turn'] = types.count('turn'); r['gen_n_decreasing'] = types.count('decreasing') // 2
        r['gen_n_slalom'] = types.count('slalom'); r['gen_n_chicane'] = types.count('chicane')
        out.append(r)
        per_corner += [(c['apex_R'], abs(c['turn_deg'])) for c in F['sig']]
    return out, per_corner


def pct(a, q): a = np.asarray([x for x in a if x == x]); return float(np.percentile(a, q)) if len(a) else np.nan


def main():
    rows, raw = real_library()
    write_csv(os.path.join(ROOT, 'stats.csv'), rows)
    use = [r for r in rows if not r['excluded'] and r['discipline'] in ('autocross', 'endurance')]
    # generator
    gen_rows = []; gpc = {}
    for ev in ('autocross', 'endurance'):
        for sev in (0.0, 0.3, 0.6, 0.8, 1.0):
            g, pc = gen_samples(ev, 60 if sev == 0.6 else 30, sev); gen_rows += g
            if sev == 0.6: gpc[ev] = pc
        g, pc = gen_samples(ev, 40, 0.6, 'code', 'proxy', seed0=5000); gen_rows += g; gpc[ev + '_cal'] = pc
        g, pc = gen_samples(ev, 40, 0.6, 'FS2027', None, seed0=9000); gen_rows += g
    write_csv(os.path.join(ROOT, 'generator_stats.csv'), gen_rows)

    # per-corner pools for the real library
    real_pc = {'autocross': [], 'endurance': []}
    real_str = {'autocross': [], 'endurance': []}
    for slug, (tr, xy, st, F, m) in raw.items():
        if m.get('excluded') or m['discipline'] not in real_pc: continue
        real_pc[m['discipline']] += [(c['apex_R'], abs(c['turn_deg'])) for c in F['sig']]
        real_str[m['discipline']] += [x['len'] for x in F['straights'] if x['len'] >= 10]

    summ = {'real': {}, 'gen': {}}
    def agg(rs, key): return [r[key] for r in rs]
    for ev in ('autocross', 'endurance'):
        R_ = [r for r in use if r['discipline'] == ev]
        summ['real'][ev] = {k: {'median': pct(agg(R_, k), 50), 'min': pct(agg(R_, k), 0), 'max': pct(agg(R_, k), 100)} for k in STAT_KEYS}
        summ['real'][ev]['n_tracks'] = len(R_)
        pc = np.array(real_pc[ev])
        summ['real'][ev]['corner_pool'] = {'n': len(pc), 'R_p10': pct(pc[:, 0], 10), 'R_p25': pct(pc[:, 0], 25), 'R_p50': pct(pc[:, 0], 50), 'R_p75': pct(pc[:, 0], 75), 'R_p90': pct(pc[:, 0], 90),
                                           'turn_p50': pct(pc[:, 1], 50), 'turn_p90': pct(pc[:, 1], 90), 'frac_turn_ge_135': float(np.mean(pc[:, 1] >= 135)),
                                           'frac_turn_ge_150': float(np.mean(pc[:, 1] >= 150)), 'frac_R_le_7p5': float(np.mean(pc[:, 0] <= 7.5)),
                                           'frac_R_11p5_to_27': float(np.mean((pc[:, 0] >= 11.5) & (pc[:, 0] <= 27)))}
        sl = np.array(real_str[ev]); summ['real'][ev]['straights_ge10'] = {'n': len(sl), 'p50': pct(sl, 50), 'p90': pct(sl, 90), 'max': pct(sl, 100)}
        for tag, filt in (('sev0.6', lambda r: r['severity_req'] == 0.6 and r['calibrate'] == 'none' and r['bands'] == 'code'),
                          ('proxycal', lambda r: r['calibrate'] == 'proxy'), ('FS2027bands', lambda r: r['bands'] == 'FS2027'),
                          ('sev0.0', lambda r: r['severity_req'] == 0.0 and r['bands'] == 'code' and r['calibrate'] == 'none'),
                          ('sev1.0', lambda r: r['severity_req'] == 1.0 and r['bands'] == 'code')):
            gr = [r for r in gen_rows if r['event'] == ev and filt(r)]
            d = {k: {'median': pct(agg(gr, k), 50), 'p10': pct(agg(gr, k), 10), 'p90': pct(agg(gr, k), 90)} for k in STAT_KEYS + ['severity_used', 'gen_n_hairpin', 'gen_n_slalom', 'gen_n_chicane']}
            d['n'] = len(gr)
            summ['gen'][ev + '_' + tag] = d
        for tag in (ev, ev + '_cal'):
            pc = np.array(gpc[tag])
            summ['gen'][tag + '_corner_pool'] = {'n': len(pc), 'R_p10': pct(pc[:, 0], 10), 'R_p25': pct(pc[:, 0], 25), 'R_p50': pct(pc[:, 0], 50), 'R_p75': pct(pc[:, 0], 75), 'R_p90': pct(pc[:, 0], 90),
                                                 'turn_p50': pct(pc[:, 1], 50), 'turn_p90': pct(pc[:, 1], 90), 'frac_turn_ge_135': float(np.mean(pc[:, 1] >= 135)),
                                                 'frac_turn_ge_150': float(np.mean(pc[:, 1] >= 150)), 'frac_R_le_7p5': float(np.mean(pc[:, 0] <= 7.5)),
                                                 'frac_R_11p5_to_27': float(np.mean((pc[:, 0] >= 11.5) & (pc[:, 0] <= 27)))}

    # ---------------- speed transfer
    FSAA_V = 22000 / 1346.5
    tf = []
    end = [r for r in use if r['discipline'] == 'endurance' and r['variant'] == 'centreline']
    ax = [r for r in use if r['discipline'] == 'autocross' and r['variant'] == 'centreline']
    vE = np.array([r['vavg_proxyB_mps'] for r in end]); vA = np.array([r['vavg_proxyB_mps'] for r in ax])
    vEh = np.array([r['vavg_proxyB_mps'] for r in end if r['confidence'] in ('H', 'M')])
    refE = float(np.median(vEh))
    for r in use:
        v = r['vavg_proxyB_mps']
        tf.append({'slug': r['slug'], 'discipline': r['discipline'], 'confidence': r['confidence'], 'variant': r['variant'], 'length_m': r['length_m'],
                   'vavg_proxyA_mps': r['vavg_proxyA_mps'], 'vavg_proxyB_mps': v, 'ratio_to_END_median_B': v / refE,
                   'fsaa_winner_equiv_vavg_mps': FSAA_V * v / refE, 'fsaa_winner_equiv_time_s': r['length_m'] / (FSAA_V * v / refE)})
    # same-layout AX (open, from rest) vs END (closed flying) for every closed centreline course
    same = []
    for slug, (tr, xy, st, F, m) in raw.items():
        if m.get('excluded') or not m['closed'] or m['discipline'] not in ('autocross', 'endurance'): continue
        tro = dict(tr); tro['closed'] = False
        tro['s'] = np.append(tr['s'], tr['L']); tro['kappa'] = np.append(tr['kappa'], tr['kappa'][0])
        vo = TS.speed_proxies(tro)['vavgB']
        same.append({'slug': slug, 'v_closed_flying': st['vavg_proxyB_mps'], 'v_open_from_rest': vo, 'ratio_open_over_closed': vo / st['vavg_proxyB_mps']})
    write_csv(os.path.join(ROOT, 'speed_transfer.csv'), tf)
    pairs = {}
    def g(slug): return next(r for r in rows if r['slug'] == slug)['vavg_proxyB_mps']
    pairs['FSG2012 AX/END'] = g('fsg2012_autocross') / g('fsg2012_endurance')
    pairs['Lincoln AX2013/END2012'] = g('fsaen2013_autocross') / g('fsaen2012_endurance')
    summ['transfer'] = {'FSAA_winner_vavg_mps': FSAA_V, 'END_ref_proxyB_median_HM_mps': refE, 'END_proxyB_all': {'median': float(np.median(vE)), 'min': float(vE.min()), 'max': float(vE.max()), 'cov': float(vE.std() / vE.mean()), 'n': len(vE)},
                        'AX_proxyB_all': {'median': float(np.median(vA)), 'min': float(vA.min()), 'max': float(vA.max()), 'n': len(vA)},
                        'AX_over_END_median_ratio': float(np.median(vA) / np.median(vE)), 'pairs': pairs, 'same_layout_open_vs_closed': same,
                        'speed_scale_winner_over_proxyB': FSAA_V / refE}
    json.dump(summ, open(os.path.join(ROOT, 'analysis_summary.json'), 'w'), indent=1, default=float)

    # ---------------- figures
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax_ = plt.subplots(2, 3, figsize=(17, 9))
    for i, ev in enumerate(('autocross', 'endurance')):
        rp = np.array(real_pc[ev]); gp = np.array(gpc[ev]); gc = np.array(gpc[ev + '_cal'])
        bins = np.logspace(np.log10(3), np.log10(60), 25)
        ax_[i, 0].hist(rp[:, 0], bins, density=True, alpha=.5, label='real (%d corners)' % len(rp)); ax_[i, 0].hist(gp[:, 0], bins, density=True, histtype='step', lw=2, label='generator sev 0.6')
        ax_[i, 0].hist(gc[:, 0], bins, density=True, histtype='step', lw=2, label='generator proxy-calibrated'); ax_[i, 0].set_xscale('log'); ax_[i, 0].set_xlabel('apex radius [m]'); ax_[i, 0].legend(); ax_[i, 0].set_title(ev + ': corner apex radius')
        b2 = np.arange(15, 241, 15)
        ax_[i, 1].hist(rp[:, 1], b2, density=True, alpha=.5, label='real'); ax_[i, 1].hist(gp[:, 1], b2, density=True, histtype='step', lw=2, label='gen sev 0.6'); ax_[i, 1].set_xlabel('|turn| per corner [deg]'); ax_[i, 1].legend(); ax_[i, 1].set_title(ev + ': corner turn angle')
        rs = [r['vavg_proxyB_mps'] for r in use if r['discipline'] == ev]
        gs = [r['vavg_proxyB_mps'] for r in gen_rows if r['event'] == ev and r['bands'] == 'code' and r['calibrate'] == 'none']
        sv = [r['severity_req'] for r in gen_rows if r['event'] == ev and r['bands'] == 'code' and r['calibrate'] == 'none']
        ax_[i, 2].scatter(sv, gs, s=8, alpha=.4, label='generator (severity sweep)')
        for v in rs: ax_[i, 2].axhline(v, color='C3', alpha=.4)
        band = G.rule_bands(ev)['avgSpeed']; ax_[i, 2].axhspan(band[0] / 3.6, band[1] / 3.6, color='g', alpha=.1, label='code avg-speed band (proxy car)')
        ax_[i, 2].set_xlabel('severity'); ax_[i, 2].set_ylabel('proxy-B avg speed [m/s]'); ax_[i, 2].set_title(ev + ': red = real tracks'); ax_[i, 2].legend(fontsize=8)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, 'real_vs_generator.png'), dpi=80)
    # library overview
    sl = [s for s in raw if not raw[s][4].get('excluded') or s.startswith('fsd')]
    nC = 5; nR = int(np.ceil(len(sl) / nC))
    fig, axs = plt.subplots(nR, nC, figsize=(4 * nC, 4 * nR)); axs = axs.ravel()
    for a in axs: a.axis('off')
    for a, s in zip(axs, sl):
        tr, xy, st, F, m = raw[s]
        a.axis('on'); a.plot(xy[0], xy[1], lw=1); a.plot(xy[0][0], xy[1][0], 'go'); a.set_aspect('equal'); a.set_title('%s\n%.0f m, %s, conf %s' % (s, st['length_m'], m['discipline'], m['confidence']), fontsize=8)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, 'library_overview.png'), dpi=60)
    print(json.dumps(summ['transfer'], indent=1, default=float))


if __name__ == '__main__':
    main()
