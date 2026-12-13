#!/usr/bin/env python3
"""Per-arm totals and p-values from a sd_summary.py table (apartments and living_room separately).

    python3 bench/fullstack/sd_summary.py esc3 stock,win,e100,tac,tacwin,tac100 > s.txt
    uv run --no-project --with scipy python bench/fullstack/arm_stats.py s.txt

p against the arm named 'stock': Fisher exact for "reached 90 %", permutation test on the mean coverage.
"""
import random
import sys
from collections import defaultdict
from scipy.stats import fisher_exact
rows=[l.split() for l in open(sys.argv[1]) if l.strip() and not l.startswith('world')]
data=defaultdict(list)
for r in rows:
    world,arm,cov=r[0],r[1],float(r[2]); end=r[6]; contact=float(r[7]); esc=int(r[8]); skip=int(r[9])
    grp='lr' if world.startswith('lr_') else 'apt'
    data[(grp,arm)].append(dict(world=world,cov=cov,end=end,contact=contact,esc=esc,skip=skip,r90=cov>=0.90,low=cov<0.5))
arms=['stock','win','e100','tac','tacwin','tac100']
def perm_p(a,b,n=20000):
    obs=abs(sum(a)/len(a)-sum(b)/len(b)); pool=a+b; k=len(a); c=0
    for _ in range(n):
        random.shuffle(pool); d=abs(sum(pool[:k])/k-sum(pool[k:])/(len(pool)-k))
        c+= d>=obs-1e-12
    return c/n
random.seed(1)
for grp in ['apt','lr']:
    print(f'== {grp}')
    print(f"{'arm':8} {'n':>3} {'r90':>6} {'p_r90':>6} {'meancov':>8} {'p_cov':>6} {'medcov':>7} {'<0.5':>5} {'plateau':>8} {'contact':>8} {'esc':>5}")
    base=data[(grp,'stock')]
    for a in arms:
        d=data[(grp,a)]; n=len(d)
        r90=sum(x['r90'] for x in d); mc=sum(x['cov'] for x in d)/n
        med=sorted(x['cov'] for x in d)[n//2]
        low=sum(x['low'] for x in d); pl=sum(x['end']=='plateau' for x in d)
        ct=sum(x['contact'] for x in d)/n; es=sum(x['esc'] for x in d)/n
        if a!='stock':
            br=sum(x['r90'] for x in base)
            p1=fisher_exact([[r90,n-r90],[br,len(base)-br]])[1]
            p2=perm_p([x['cov'] for x in d],[x['cov'] for x in base])
        else: p1=p2=float('nan')
        print(f"{a:8} {n:3} {r90:3}/{n:<2} {p1:6.3f} {mc:8.3f} {p2:6.3f} {med:7.3f} {low:5} {pl:8} {ct:8.1f} {es:5.1f}")
# per-world best arm table
print('== per world mean cov (apt)')
worlds=sorted({x['world'] for (g,a),v in data.items() if g=='apt' for x in v})
print('world        '+' '.join(f'{a:>7}' for a in arms))
for w in worlds:
    print(f'{w:12} '+' '.join(f"{sum(x['cov'] for x in data[('apt',a)] if x['world']==w)/2:7.3f}" for a in arms))
