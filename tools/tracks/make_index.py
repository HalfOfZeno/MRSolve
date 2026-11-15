"""Write ../index.csv: one row per library track with the recommended
scoring-ensemble tier and weight (see REPORT.md section 4).  python3 -I make_index.py"""
import os, glob, json, csv

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# slug: (tier, weight_within_real_pool, use_as) ; use_as = endurance | autocross | both
PLAN = {
    'fsg2023_layout': ('A', 2.0, 'both'),               # FS rules, recent, FSAA-like 1.22 km lap; FSG runs AX on the END layout
    'fsaen2012_endurance': ('A', 1.0, 'endurance'),
    'fsg2010_endurance': ('A', 1.0, 'endurance'),
    'fsaem2014_endurance': ('A', 1.0, 'endurance'),
    'fsaea2011_endurance': ('A', 1.0, 'endurance'),
    'fsg2012_autocross': ('A', 1.0, 'autocross'),
    'fsaen2013_autocross': ('A', 1.0, 'autocross'),
    'fsaen2019_endurance_oltra': ('B', 0.25, 'endurance'),          # two digitisations of one course share 0.5
    'fsaen2019_endurance_openlap_perrin': ('B', 0.25, 'endurance'),
    'fsa2012_endurance': ('B', 0.5, 'endurance'),                   # 81 m straight (FS limit 80)
    'fsg2012_endurance': ('B', 0.5, 'endurance'),                   # 93 m straight, 1.42 km lap
    'fsc2011_endurance': ('B', 0.5, 'endurance'),                   # confidence L (discipline assumed)
    'fsg2006_autocross': ('B', 0.5, 'autocross'),                   # sub-3 m pinch points in the source, 0.53 km
    'fsaej2019_endurance_ailine': ('B', 0.5, 'endurance'),          # racing line, not centreline
    'fsaej2024_ase_endurance_ailine': ('B', 0.5, 'endurance'),      # 15 Nov 2026: Aichi Sky Expo (FSAE-J since 2024), racing line
}


def main():
    rows = []
    for jp in sorted(glob.glob(os.path.join(ROOT, 'data/*/*.json'))):
        m = json.load(open(jp)); slug = os.path.basename(jp)[:-5]
        tier, w, use = PLAN.get(slug, ('X', 0.0, 'none'))
        rc = m['fs2027_rule_check']
        rows.append({'slug': slug, 'csv': os.path.relpath(jp[:-5] + '.csv', ROOT), 'name': m['name'], 'year': m['year'],
                     'discipline': m['discipline'], 'closed': m['closed'], 'length_m': m['length_m'], 'confidence': m['confidence'],
                     'variant': m.get('variant', 'centreline'), 'fs2027_pass_excl_slalom': rc['all_checked_pass'],
                     'ensemble_tier': tier, 'weight_in_real_pool': w, 'use_as': use,
                     'vavg_proxyB_mps': round(m['stats']['vavg_proxyB_mps'], 3)})
    with open(os.path.join(ROOT, 'index.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print(len(rows), 'rows;', sum(r['ensemble_tier'] == 'A' for r in rows), 'tier A,', sum(r['ensemble_tier'] == 'B' for r in rows), 'tier B')


if __name__ == '__main__':
    main()
