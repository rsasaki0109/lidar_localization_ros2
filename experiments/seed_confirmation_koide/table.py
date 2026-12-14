#!/usr/bin/env python3
"""Summary over places where upstream (odometry seed) tracks right seeds (>= 3 of 4 end accepted within 1 m with no
accepted scan > 1 m); other places listed separately. Variants: up_odom, hold_odom, up_pred, gs_pred."""
import csv, os, statistics as st
K = os.path.dirname(os.path.abspath(__file__))
V = ['up_odom', 'hold_odom', 'up_pred', 'gs_pred']
def load(v, s): return {r['name']: r for r in csv.DictReader(open(f'{K}/res_{v}_{s}.csv'))}
for s in ['o02b', 'kidb']:
    D = {v: load(v, s) for v in V}
    places = sorted({n.split('_')[0] for n in D['up_odom']}, key=lambda p: (p[0] != 'P', int(p[1:])))
    good = lambda r: int(r['accepted_over_1m']) == 0 and int(r['first_ok_idx']) >= 0
    valid = [p for p in places if sum(good(r) for n, r in D['up_odom'].items() if n.startswith(p + '_R')) >= 3]
    print(f'== {s}: valid places {valid}; excluded {[p for p in places if p not in valid]}')
    for v in V:
        for kind in 'PM':
            rows = [r for n, r in D[v].items() if n.split('_')[0] in valid and n[0] == kind]
            W = [r for r in rows if r['name'].split('_')[1][0] in 'WY']
            R = [r for r in rows if r['name'].split('_')[1][0] == 'R']
            wa = [r for r in W if int(r['accepted_over_1m']) > 0]
            wscans = sum(int(r['accepted_over_1m']) for r in wa)
            ref = sum(int(r['accepted']) == 0 for r in W)
            rg = [r for r in R if good(r)]
            fa = [int(r['first_ok_idx']) for r in rg]
            never = [r['name'] for r in R if int(r['accepted']) == 0]
            bad = [r['name'] for r in R if int(r['accepted_over_1m']) > 0]
            print(f"  {v:10} {'parked' if kind == 'P' else 'moving'}: wrong seeds {len(W)}: published >1 m {len(wa)} "
                  f"({wscans} scans, max {max([float(r['max_err_accepted']) for r in wa], default=0):.1f} m), refused {ref} | "
                  f"right {len(R)}: good {len(rg)}, first good scan median {st.median(fa) if fa else '-'} max {max(fa) if fa else '-'} | "
                  f"never accepted {never} | right but >1 m {bad}")
