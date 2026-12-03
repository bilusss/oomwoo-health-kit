"""Survey Swiss Dwellings v3 geometries.csv: entity types/subtypes, apartments, sizes.

    uv run --no-project --with pandas --with shapely python -I bench/worldgen/sd_survey.py GEOMETRIES_CSV OUT_PARQUET
Writes a per-apartment summary (residential units only) to OUT_PARQUET for picking apartments.
"""
import sys

import pandas as pd
from shapely import wkt


def main():
    src, out = sys.argv[1], sys.argv[2]
    df = pd.read_csv(src, usecols=['apartment_id', 'site_id', 'building_id', 'floor_id', 'unit_id', 'area_id',
                                   'unit_usage', 'entity_type', 'entity_subtype', 'geometry', 'elevation', 'height'])
    print(df.shape)
    print(df.groupby(['entity_type', 'entity_subtype']).size().sort_values(ascending=False).to_string())
    res = df[(df.unit_usage == 'RESIDENTIAL') & (df.entity_type == 'area')].copy()
    res['area_m2'] = res.geometry.map(lambda g: wkt.loads(g).area)
    g = res.groupby('apartment_id')
    summ = pd.DataFrame({
        'site_id': g.site_id.first(), 'floor_id': g.floor_id.first(),
        'n_areas': g.size(), 'm2': g.area_m2.sum(),
        'rooms': g.entity_subtype.apply(lambda s: ','.join(sorted(s))),
        'n_room': g.entity_subtype.apply(lambda s: int((s == 'ROOM').sum())),
        'n_floors': g.floor_id.nunique(),
    })
    print(summ.describe().to_string())
    print(summ.n_floors.value_counts().head())
    summ.to_parquet(out)


if __name__ == '__main__':
    main()
