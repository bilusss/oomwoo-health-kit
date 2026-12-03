"""Pick candidate apartments from Swiss Dwellings v3 and write all their rows to a small parquet.

    uv run --no-project --with pandas --with shapely --with pyarrow python -I bench/worldgen/sd_extract.py \
        GEOMETRIES_CSV OUT_PARQUET [N_PER_BUCKET]
Candidates: residential, one floor, an entrance door, a bathroom, a kitchen (area or feature), a living area (LIVING_ROOM,
LIVING_DINING or ROOM), no stairs or elevator, 30-140 m2 of interior floor. Sampled evenly from size buckets
(seeded) so small flats and family flats are both there. Data: Swiss Dwellings v3.0.0, Archilyse AG, CC BY 4.0,
https://zenodo.org/records/7788422.
"""
import sys

import pandas as pd
from shapely import wkt

INTERIOR = {'ROOM', 'BEDROOM', 'LIVING_ROOM', 'LIVING_DINING', 'DINING', 'KITCHEN', 'KITCHEN_DINING', 'CORRIDOR',
            'BATHROOM', 'STOREROOM', 'STUDIO'}
BUCKETS = [(30, 55), (55, 75), (75, 95), (95, 115), (115, 140)]


def main():
    src, out = sys.argv[1], sys.argv[2]
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 60
    df = pd.read_csv(src)
    df = df[df.unit_usage == 'RESIDENTIAL']
    by = df.groupby('apartment_id')
    floors = by.floor_id.nunique()
    kinds = by.apply(lambda g: set(zip(g.entity_type, g.entity_subtype)))
    ok = []
    for apt, k in kinds.items():
        if floors[apt] != 1:
            continue
        if ('opening', 'ENTRANCE_DOOR') not in k or ('area', 'BATHROOM') not in k:
            continue
        if not ({('area', 'KITCHEN'), ('feature', 'KITCHEN'), ('area', 'KITCHEN_DINING')} & k):
            continue
        if not ({('area', 'LIVING_ROOM'), ('area', 'LIVING_DINING'), ('area', 'ROOM')} & k):
            continue
        if {('feature', 'STAIRS'), ('feature', 'ELEVATOR'), ('area', 'STAIRCASE')} & k:
            continue
        ok.append(apt)
    cand = df[df.apartment_id.isin(ok) & (df.entity_type == 'area') & df.entity_subtype.isin(INTERIOR)].copy()
    cand['m2'] = cand.geometry.map(lambda g: wkt.loads(g).area)
    m2 = cand.groupby('apartment_id').m2.sum()
    picks = []
    for lo, hi in BUCKETS:
        b = m2[(m2 >= lo) & (m2 < hi)]
        picks += list(b.sample(min(n, len(b)), random_state=7).index)
        print(f'{lo}-{hi} m2: {len(b)} candidates, picked {min(n, len(b))}')
    rows = df[df.apartment_id.isin(picks)]
    # the walls without an apartment id on those floors (staircase, shafts) are not needed: the world is built
    # from the apartment's own floor areas
    rows.to_parquet(out)
    pd.Series(m2[picks]).rename('m2').to_csv(out.replace('.parquet', '_m2.csv'))
    print(len(ok), 'candidates;', len(picks), 'picked;', len(rows), 'rows ->', out)


if __name__ == '__main__':
    main()
