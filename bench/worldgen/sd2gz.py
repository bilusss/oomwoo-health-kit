#!/usr/bin/env python3
"""Turn a Swiss Dwellings apartment into a furnished Gazebo world and the map a 2D-LiDAR robot would build of it.

Run from the kit root (the dataset is untrusted input: paths go in as arguments, Python runs with -I):
  uv run --no-project --with pandas --with pyarrow --with shapely --with numpy --with scipy --with matplotlib \
      python -I bench/worldgen/sd2gz.py CANDIDATES.parquet OUT_DIR APARTMENT_ID[=NAME] [...] [--seed N]

Per apartment it writes OUT_DIR/NAME/: NAME.world (SDF built from boxes and cylinders only: gpu_lidar under llvmpipe
misses meshes), NAME.yaml + NAME.pgm (the map: the section at the LiDAR plane, 8.8 cm, in 0.05 m cells, written the
way SLAM leaves it: faces it can see are occupied, the inside of walls and furniture is unknown), NAME.json (spawn,
rooms, every piece of furniture with its variant, stats), spawn.args (launch arguments) and NAME_plan.png.

Floor plans: Swiss Dwellings v3.0.0 by Archilyse AG, CC BY 4.0, https://zenodo.org/records/7788422. Kept from a plan:
the rooms, the doors between them (open, the leaf at 90 degrees), the entrance and balcony doors (closed), and the fixed
fittings (kitchen units, bathtub, shower, toilet, basin, washing machine, built-in cupboards). Walls are rebuilt as
the complement of the floor. Furniture is not in the dataset: it is placed by the rules in this file with common
European dimensions, and each piece's variant (on legs or solid, wall-hung or standing) comes from a seeded RNG,
because for a robot vacuum that is what matters: what the LiDAR plane sees, what only the bumper (1.25-7.9 cm) meets,
and what the robot can drive under (its top is at 9.7 cm).
"""
import argparse
import hashlib
import json
import math
import os
from dataclasses import dataclass, field

import numpy as np
import pandas as pd
import shapely
from scipy import ndimage
from shapely import wkt
from shapely.affinity import rotate as a_rotate
from shapely.affinity import translate as a_translate
from shapely.geometry import MultiPolygon, Point, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

ROBOT_R = 0.1745        # bumper radius
ROBOT_TOP = 0.097       # top of the LiDAR housing
LIDAR_Z = 0.088         # scan plane
BLOCK_Z = 0.012         # lower than this the wheels roll over it
FINE = 0.01             # raster for walls and map
MAP_RES = 0.05
WALL_T = 0.30           # wall band kept around the floor
WALL_H = 1.0            # walls are cut at 1 m so the GUI can look in; the LiDAR only needs 8.8 cm
CLOSE_GAP = 0.025       # gaps between areas narrower than 5 cm are drawing slivers, not walls
WALK = 0.25             # half of the 0.5 m walkway people need between furniture

INTERIOR = {'ROOM', 'BEDROOM', 'LIVING_ROOM', 'LIVING_DINING', 'DINING', 'KITCHEN', 'KITCHEN_DINING', 'CORRIDOR',
            'BATHROOM', 'STOREROOM', 'STUDIO'}
OUTDOOR = {'BALCONY', 'LOGGIA', 'TERRACE', 'PATIO', 'WINTERGARTEN', 'GARDEN'}
PRIVACY = {'BATHROOM': 6, 'STOREROOM': 5, 'BEDROOM': 4, 'ROOM': 4, 'STUDIO': 3, 'KITCHEN': 2, 'KITCHEN_DINING': 2,
           'DINING': 2, 'LIVING_ROOM': 1, 'LIVING_DINING': 1, 'CORRIDOR': 0}
SOURCE = ('Swiss Dwellings v3.0.0 (Archilyse AG), CC BY 4.0, https://zenodo.org/records/7788422')
# Light things a robot vacuum pushes around instead of jamming on them: free bodies with their real mass (kg) and a
# floor friction of 0.3. The robot (2.9 kg, wheel friction 0.2) can push up to about 5 N; static shoes behaved like
# a 6 cm kerb the robot wedged on (sd1). Chairs, lamps, coat stands and furniture stay static.
PUSHABLE = {'shoes': 0.6, 'toy': 0.15, 'bag': 1.0, 'laundry_basket': 1.0, 'pet_bowls': 0.4, 'scale': 1.2,
            'bin': 1.5, 'umbrella_stand': 1.0, 'bean_bag': 2.0}
PUSH_MU = 0.3
# What a tidy flat does not have on the floor (the furniture, fittings and doors stay as they are)
LOOSE = ('shoes', 'toy', 'bag', 'laundry_basket', 'pet_bowls', 'scale', 'umbrella_stand', 'bean_bag')

MAT = {
    'wall': (0.86, 0.85, 0.83), 'floor': (0.74, 0.62, 0.47), 'white': (0.95, 0.95, 0.94), 'kick': (0.25, 0.25, 0.26),
    'worktop': (0.33, 0.32, 0.31), 'oak': (0.78, 0.64, 0.45), 'walnut': (0.45, 0.32, 0.22), 'grey': (0.56, 0.58, 0.61),
    'blue': (0.31, 0.41, 0.56), 'beige': (0.80, 0.74, 0.63), 'green_f': (0.38, 0.47, 0.38), 'charcoal': (0.27, 0.28, 0.3),
    'linen': (0.93, 0.92, 0.88), 'pillow': (0.99, 0.99, 0.99), 'duvet_a': (0.84, 0.88, 0.93),
    'duvet_b': (0.93, 0.89, 0.82), 'duvet_c': (0.82, 0.86, 0.82), 'black': (0.12, 0.12, 0.13),
    'metal': (0.63, 0.64, 0.66), 'ceramic': (0.97, 0.97, 0.98), 'basin': (0.86, 0.91, 0.95), 'glass': (0.70, 0.85, 0.90),
    'leaf': (0.27, 0.50, 0.27), 'pot': (0.66, 0.37, 0.26), 'door': (0.94, 0.93, 0.91), 'curtain': (0.85, 0.85, 0.80),
    'toy_r': (0.86, 0.22, 0.20), 'toy_y': (0.95, 0.80, 0.20), 'toy_b': (0.20, 0.46, 0.85), 'shoe': (0.20, 0.20, 0.22),
    'shoe2': (0.56, 0.39, 0.25), 'shoe3': (0.85, 0.85, 0.86), 'dock': (0.14, 0.14, 0.15), 'tv': (0.05, 0.05, 0.06),
    'basket': (0.76, 0.66, 0.48), 'bag': (0.30, 0.25, 0.35), 'mat': (0.55, 0.45, 0.40), 'bowl': (0.75, 0.25, 0.2),
}


# ----------------------------------------------------------------------------------------------- primitives
@dataclass
class Part:
    kind: str           # 'box' or 'cyl'
    x: float
    y: float
    yaw: float
    sx: float           # box size; for a cylinder sx = sy = diameter
    sy: float
    z0: float
    z1: float
    mat: str
    collide: bool

    def footprint(self):
        if self.kind == 'cyl':
            return Point(self.x, self.y).buffer(self.sx / 2, 12)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        hx, hy = self.sx / 2, self.sy / 2
        return Polygon([(self.x + c * u - s * v, self.y + s * u + c * v)
                        for u, v in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))])

    @property
    def lidar(self):        # seen by the scan plane
        return self.z0 <= LIDAR_Z <= self.z1

    @property
    def blocks(self):       # the robot body cannot be where this is
        return self.z0 < ROBOT_TOP and self.z1 > BLOCK_Z


class Frame:
    """Local frame: u along the wall (or the item's width), v into the room; origin at the back centre."""

    def __init__(self, x, y, yaw):
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)
        self.c, self.s = math.cos(yaw), math.sin(yaw)

    def pt(self, u, v):
        return (self.x + self.c * u - self.s * v, self.y + self.s * u + self.c * v)

    def vec(self, u, v):
        return np.array([self.c * u - self.s * v, self.s * u + self.c * v])

    def sub(self, u, v, dyaw=0.0):
        x, y = self.pt(u, v)
        return Frame(x, y, self.yaw + dyaw)

    def rect(self, u0, v0, u1, v1):
        return Polygon([self.pt(u0, v0), self.pt(u1, v0), self.pt(u1, v1), self.pt(u0, v1)])

    def circle(self, u, v, r):
        return Point(self.pt(u, v)).buffer(r, 12)

    def box(self, u0, v0, u1, v1, z0, z1, mat, collide=None):
        x, y = self.pt((u0 + u1) / 2, (v0 + v1) / 2)
        return Part('box', x, y, self.yaw, abs(u1 - u0), abs(v1 - v0), z0, z1, mat,
                    z0 < 0.25 if collide is None else collide)

    def cyl(self, u, v, r, z0, z1, mat, collide=None):
        x, y = self.pt(u, v)
        return Part('cyl', x, y, 0.0, 2 * r, 2 * r, z0, z1, mat, z0 < 0.25 if collide is None else collide)


@dataclass
class Item:
    kind: str
    variant: str
    parts: list
    fp: Polygon                      # footprint, kept clear of other footprints and of keep-out zones
    clear: list = field(default_factory=list)   # zones that must stay free of footprints (use, walking)
    tall: bool = False               # may not stand in front of a window
    room: int = -1
    name: str = ''
    fixed: bool = False              # from the dataset
    access: list = None              # zones that must stay reachable on foot (default: the clear zones)
    top: tuple = None                # kitchen counter: frame, width, depth (for the sink and hob)
    chunks: list = None              # movable sub-assemblies: (first part, end part, pivot, pull-out direction)
    hinge: tuple = None              # door leaf: hinge point, direction of the opening, room normal


def legs4(F, u0, v0, u1, v1, inset, s, z1, mat):
    out = []
    for u in (u0 + inset, u1 - inset):
        for v in (v0 + inset, v1 - inset):
            out.append(F.box(u - s / 2, v - s / 2, u + s / 2, v + s / 2, 0.0, z1, mat))
    return out


def pick(rng, options, p=None):
    return options[int(rng.choice(len(options), p=p))]


# ----------------------------------------------------------------------------------------------- catalogue
# Every builder takes the frame at the item's back centre and returns an Item. Dimensions are common European ones.
def mk_bed(F, rng, w, variant):
    W, D, hb = w + 0.10, 2.10, 0.05
    c = float(rng.uniform(0.16, 0.24)) if variant == 'legs' else 0.0
    wood = pick(rng, ['oak', 'walnut', 'white'])
    p = [F.box(-W / 2, 0, W / 2, hb, c, 0.95, wood), F.box(-W / 2, hb, W / 2, D, c, 0.34, wood)]
    if variant == 'legs':
        p += legs4(F, -W / 2, hb, W / 2, D, 0.03, 0.05, c, wood)
        if w > 1.2:
            p.append(F.box(-0.025, D / 2 - 0.025, 0.025, D / 2 + 0.025, 0.0, c, wood))
    p.append(F.box(-W / 2 + 0.04, hb + 0.02, W / 2 - 0.04, D - 0.03, 0.34, 0.54, 'linen'))
    n = 2 if w > 1.2 else 1
    pw = (W - 0.16) / n
    for i in range(n):
        u0 = -W / 2 + 0.08 + i * pw
        p.append(F.box(u0 + 0.02, hb + 0.06, u0 + pw - 0.02, hb + 0.48, 0.54, 0.64, 'pillow'))
    p.append(F.box(-W / 2 + 0.02, hb + 0.62, W / 2 - 0.02, D - 0.01, 0.54, 0.58, pick(rng, ['duvet_a', 'duvet_b',
                                                                                           'duvet_c'])))
    return Item('bed', f'{variant} {w:.1f}' + (f' clear {c:.2f}' if c else ''), p, F.rect(-W / 2, 0, W / 2, D))


def mk_nightstand(F, rng, variant):
    W, D, H = 0.45, 0.40, 0.55
    wood = pick(rng, ['oak', 'walnut', 'white'])
    if variant == 'legs':
        p = legs4(F, -W / 2, 0, W / 2, D, 0.03, 0.03, 0.17, wood) + [F.box(-W / 2, 0, W / 2, D, 0.17, H, wood)]
    else:
        p = [F.box(-W / 2, 0, W / 2, D, 0.0, H, wood)]
    return Item('nightstand', variant, p, F.rect(-W / 2, 0, W / 2, D))


def mk_wardrobe(F, rng, W):
    D = 0.60
    p = [F.box(-W / 2, 0, W / 2, D, 0.0, 2.2, pick(rng, ['white', 'oak', 'white']))]
    return Item('wardrobe', f'{W:.1f}', p, F.rect(-W / 2, 0, W / 2, D), [F.rect(-W / 2, D, W / 2, D + 0.7)], tall=True)


def mk_cabinet(F, rng, kind, W, D, H, variant, tall=False, clear=0.6):
    """Dressers, sideboards, shoe cabinets, bookshelves, TV units: legs, solid, or hung on the wall."""
    wood = pick(rng, ['oak', 'walnut', 'white', 'grey'])
    if variant == 'legs':
        c = 0.13
        p = legs4(F, -W / 2, 0, W / 2, D, 0.03, 0.035, c, 'metal') + [F.box(-W / 2, 0, W / 2, D, c, H, wood)]
    elif variant == 'wall':
        p = [F.box(-W / 2, 0, W / 2, D, 0.25, max(H, 0.6), wood)]
    else:
        p = [F.box(-W / 2, 0, W / 2, D, 0.0, H, wood)]
    if kind == 'tv_unit':
        top = max(z.z1 for z in p)
        p.append(F.box(-0.62, 0.08, 0.62, 0.12, top, top + 0.72, 'tv', collide=False))
    return Item(kind, variant, p, F.rect(-W / 2, 0, W / 2, D),
                [F.rect(-W / 2, D, W / 2, D + clear)] if clear else [], tall=tall)


def mk_sofa(F, rng, W, variant, chaise=0):
    D = 0.92
    c = {'legs': float(rng.uniform(0.12, 0.16)), 'low': 0.04, 'skirt': 0.0}[variant]
    fab = pick(rng, ['grey', 'blue', 'beige', 'green_f', 'charcoal'])
    arm, back = 0.16, 0.22
    p = [F.box(-W / 2, 0, W / 2, D, c, 0.40, fab)]
    fps = [F.rect(-W / 2, 0, W / 2, D)]
    legs = [(-W / 2 + 0.04, 0.04), (W / 2 - 0.04, 0.04), (-W / 2 + 0.04, D - 0.04), (W / 2 - 0.04, D - 0.04)]
    if W > 1.9:
        legs += [(0, 0.04), (0, D - 0.04)]
    if chaise:
        cu0, cu1 = (-W / 2, -W / 2 + 0.95) if chaise < 0 else (W / 2 - 0.95, W / 2)
        p.append(F.box(cu0, D, cu1, 1.65, c, 0.40, fab))
        fps.append(F.rect(cu0, D - 0.01, cu1, 1.65))
        legs += [(cu0 + 0.04, 1.61), (cu1 - 0.04, 1.61)]
    if variant == 'legs':
        for u, v in legs:
            p.append(F.box(u - 0.02, v - 0.02, u + 0.02, v + 0.02, 0.0, c, 'walnut'))
    p.append(F.box(-W / 2, 0, W / 2, back, 0.40, 0.82, fab))
    a0 = -W / 2 + (0 if chaise < 0 else arm)
    a1 = W / 2 - (0 if chaise > 0 else arm)
    if chaise >= 0:
        p.append(F.box(-W / 2, back, -W / 2 + arm, D, 0.40, 0.62, fab))
    if chaise <= 0:
        p.append(F.box(W / 2 - arm, back, W / 2, D, 0.40, 0.62, fab))
    n = 3 if a1 - a0 > 1.7 else 2
    cw = (a1 - a0) / n
    for i in range(n):
        p.append(F.box(a0 + i * cw + 0.01, back, a0 + (i + 1) * cw - 0.01, D - 0.02, 0.40, 0.47, fab, collide=False))
    fp = unary_union(fps)
    return Item('sofa', f'{variant} {W:.1f}' + (' corner' if chaise else '') + (f' clear {c:.2f}' if c > 0.05 else ''),
                p, fp, [F.rect(-W / 2, D, W / 2, D + 0.40)] if not chaise else [])


def mk_armchair(F, rng, variant):
    W, D = 0.80, 0.85
    c = 0.14 if variant == 'legs' else 0.0
    fab = pick(rng, ['grey', 'blue', 'beige', 'green_f'])
    p = [F.box(-W / 2, 0, W / 2, D, c, 0.42, fab), F.box(-W / 2, 0, W / 2, 0.2, 0.42, 0.85, fab),
         F.box(-W / 2, 0.2, -W / 2 + 0.13, D, 0.42, 0.62, fab), F.box(W / 2 - 0.13, 0.2, W / 2, D, 0.42, 0.62, fab)]
    if variant == 'legs':
        p += legs4(F, -W / 2, 0, W / 2, D, 0.04, 0.035, c, 'walnut')
    return Item('armchair', variant, p, F.rect(-W / 2, 0, W / 2, D), [F.rect(-W / 2, D, W / 2, D + 0.35)])


def mk_coffee_table(F, rng, W, D, variant):
    wood = pick(rng, ['oak', 'walnut', 'white', 'black'])
    if variant == 'legs':
        p = legs4(F, -W / 2, 0, W / 2, D, 0.03, 0.04, 0.37, wood) + [F.box(-W / 2, 0, W / 2, D, 0.37, 0.41, wood)]
        fp = F.rect(-W / 2, 0, W / 2, D)
    elif variant == 'round':
        r = W / 2
        p = [F.cyl(0, r, 0.20, 0.0, 0.03, 'metal'), F.cyl(0, r, 0.04, 0.03, 0.37, 'metal'),
             F.cyl(0, r, r, 0.37, 0.41, wood)]
        fp = F.circle(0, r, r)
    else:
        p = [F.box(-W / 2, 0, W / 2, D, 0.0, 0.40, wood)]
        fp = F.rect(-W / 2, 0, W / 2, D)
    return Item('coffee_table', variant, p, fp)


def mk_floor_lamp(F):
    p = [F.cyl(0, 0, 0.14, 0.0, 0.025, 'black'), F.cyl(0, 0, 0.012, 0.025, 1.45, 'metal'),
         F.cyl(0, 0, 0.21, 1.40, 1.70, 'linen', collide=False)]
    return Item('floor_lamp', 'disc base', p, F.circle(0, 0, 0.16))


def mk_plant(F, rng):
    r = float(rng.uniform(0.14, 0.22))
    p = [F.cyl(0, 0, r, 0.0, float(rng.uniform(0.28, 0.45)), 'pot'),
         F.cyl(0, 0, r * 1.8, 0.5, float(rng.uniform(0.9, 1.5)), 'leaf', collide=False)]
    return Item('plant', f'pot r {r:.2f}', p, F.circle(0, 0, r + 0.01))


def mk_chair(F, rng, variant, mat):
    """Dining chair; F at the seat's back edge centre, v toward the table."""
    W, D = 0.44, 0.48
    if variant == 'cantilever':      # two tubes on the floor, under the bumper's reach but not the LiDAR's
        p = [F.box(-W / 2, 0.02, -W / 2 + 0.025, D, 0.0, 0.025, 'metal'),
             F.box(W / 2 - 0.025, 0.02, W / 2, D, 0.0, 0.025, 'metal'),
             F.box(-W / 2, 0.0, -W / 2 + 0.025, 0.03, 0.0, 0.45, 'metal'),
             F.box(W / 2 - 0.025, 0.0, W / 2, 0.03, 0.0, 0.45, 'metal')]
    else:
        p = legs4(F, -W / 2, 0, W / 2, D, 0.02, 0.03, 0.44, mat)
    p += [F.box(-W / 2, 0, W / 2, D, 0.44, 0.47, mat), F.box(-W / 2, 0, W / 2, 0.03, 0.47, 0.90, mat)]
    return p, F.rect(-W / 2, 0, W / 2, D)


def mk_dining(F, rng, shape, W, D, n_side, chair_variant):
    """Table with chairs on its long sides (rect), around it (round) or on the front only (wall). F at the centre."""
    wood = pick(rng, ['oak', 'walnut', 'white'])
    cmat = pick(rng, ['oak', 'walnut', 'black', 'white'])
    p, fps, clears, chunks = [], [], [], []
    if shape == 'round':
        r = W / 2
        p += [F.cyl(0, 0, 0.26, 0.0, 0.03, 'metal'), F.cyl(0, 0, 0.06, 0.03, 0.72, 'metal'),
              F.cyl(0, 0, r, 0.72, 0.75, wood)]
        fps.append(F.circle(0, 0, r))
        for k in range(4):
            a = math.pi / 4 + k * math.pi / 2
            G = F.sub(math.cos(a) * (r + 0.44), math.sin(a) * (r + 0.44), a + math.pi / 2)
            cp, cfp = mk_chair(G, rng, chair_variant, cmat)
            chunks.append((len(p), len(p) + len(cp), G.pt(0, 0.24), -G.vec(0, 1)))
            p += cp
            fps.append(cfp)
            clears.append(G.rect(-0.22, -0.35, 0.22, 0.0))
    else:
        p += legs4(F, -W / 2, -D / 2, W / 2, D / 2, 0.05, 0.06, 0.72, wood)
        p.append(F.box(-W / 2, -D / 2, W / 2, D / 2, 0.72, 0.75, wood))
        fps.append(F.rect(-W / 2, -D / 2, W / 2, D / 2))
        sides = (1,) if shape == 'wall' else (1, -1)
        for side in sides:
            for i in range(n_side):
                u = -W / 2 + (i + 0.5) * W / n_side
                v = side * (D / 2 + 0.44)       # seat back edge; its front is 4 cm under the table edge
                G = F.sub(u, v, 0.0 if side < 0 else math.pi)
                cp, cfp = mk_chair(G, rng, chair_variant, cmat)
                chunks.append((len(p), len(p) + len(cp), G.pt(0, 0.24), -G.vec(0, 1)))
                p += cp
                fps.append(cfp)
                clears.append(G.rect(-0.22, -0.35, 0.22, 0.0))
    name = f'{shape} {W:.1f}x{D:.1f}' if shape != 'round' else f'round {W:.1f}'
    it = Item('dining', f'{name}, {len(clears)} chairs {chair_variant}', p, unary_union(fps), clears)
    it.chunks = chunks
    return it


def mk_desk(F, rng, W, D, variant):
    wood = pick(rng, ['oak', 'white', 'walnut'])
    p = [F.box(-W / 2, 0, W / 2, D, 0.72, 0.75, wood)]
    if variant == 'panels':
        p += [F.box(-W / 2, 0, -W / 2 + 0.025, D, 0.0, 0.72, wood), F.box(W / 2 - 0.025, 0, W / 2, D, 0.0, 0.72, wood)]
    elif variant == 'pedestal':
        p += [F.box(-W / 2, 0, -W / 2 + 0.42, D - 0.02, 0.0, 0.72, wood)]
        p += [F.box(W / 2 - 0.05, 0.02, W / 2 - 0.01, 0.06, 0.0, 0.72, 'metal'),
              F.box(W / 2 - 0.05, D - 0.06, W / 2 - 0.01, D - 0.02, 0.0, 0.72, 'metal')]
    else:
        p += legs4(F, -W / 2, 0, W / 2, D, 0.03, 0.04, 0.72, 'metal')
    # office chair, pushed half under the desk: five-arm base under the LiDAR plane, only its hub reaches it
    G = F.sub(0.0, D + 0.08)
    c0 = len(p)
    for k in range(5):
        a = math.pi / 2 + k * 2 * math.pi / 5
        H = G.sub(0, 0, a - math.pi / 2)
        p.append(H.box(-0.02, 0.05, 0.02, 0.30, 0.05, 0.085, 'black'))
        p.append(H.cyl(0.0, 0.31, 0.025, 0.0, 0.05, 'black'))
    p += [G.cyl(0, 0, 0.05, 0.05, 0.12, 'black'), G.cyl(0, 0, 0.025, 0.12, 0.45, 'metal'),
          G.box(-0.25, -0.25, 0.25, 0.25, 0.45, 0.53, 'charcoal', collide=False),
          G.box(-0.23, 0.22, 0.23, 0.27, 0.53, 1.05, 'charcoal', collide=False)]
    fp = unary_union([F.rect(-W / 2, 0, W / 2, D), G.circle(0, 0, 0.34)])
    it = Item('desk', f'{variant} {W:.1f}, office chair', p, fp, [F.rect(-W / 2, D, W / 2, D + 0.75)])
    it.chunks = [(c0, len(p), G.pt(0, 0), F.vec(0, 1))]
    return it


def mk_simple(F, kind, variant, parts, fp, clear=None):
    return Item(kind, variant, parts, fp, clear or [])


# ----------------------------------------------------------------------------------------------- the plan
@dataclass
class Room:
    rid: int
    sub: str
    role: str
    poly: Polygon
    area: float
    runs: list = field(default_factory=list)
    opens: list = field(default_factory=list)
    anchors: list = field(default_factory=list)   # zones a person must be able to reach (doors, fronts, bed sides)
    keep: list = field(default_factory=list)      # zones no footprint may enter
    fps: list = field(default_factory=list)       # footprints standing in the room
    door_pts: list = field(default_factory=list)


@dataclass
class Door:
    poly: Polygon
    kind: str            # inner | entrance | balcony | closed
    rooms: list
    width: float = 0.0
    faces: dict = field(default_factory=dict)     # rid -> (a, b, n into that room)
    swing: int = -1


def mrr_frame(poly, floor, others, prefer='long'):
    """Oriented rectangle of a fitting: frame at the centre of its back side (the long side against a wall when
    there is one), its width and depth, and which sides face open floor (exposed: front, left end, right end, back)."""
    r = poly.minimum_rotated_rectangle
    c = np.asarray(r.exterior.coords)[:4]
    ctr = c.mean(axis=0)
    sides = []
    for i in range(4):
        a, b = c[i], c[(i + 1) % 4]
        mid = (a + b) / 2
        n_out = mid - ctr
        n_out /= np.linalg.norm(n_out) + 1e-9
        probe = mid + n_out * 0.08
        exposed = bool(floor.contains(Point(probe))) and not any(o.contains(Point(probe)) for o in others)
        sides.append(dict(a=a, b=b, mid=mid, n=n_out, len=float(np.linalg.norm(b - a)), exposed=exposed))
    # back = the first side against a wall, long sides first (a toilet: short sides first)
    sgn = 1 if prefer == 'short' else -1
    order = sorted(range(4), key=lambda i: (sgn * round(sides[i]['len'], 2), sides[i]['exposed']))
    bi = next((i for i in order if not sides[i]['exposed']), order[0])
    back = sides[bi]
    n_in = -back['n']
    yaw = math.atan2(n_in[1], n_in[0]) - math.pi / 2
    F = Frame(back['mid'][0], back['mid'][1], yaw)
    W = back['len']
    D = sides[(bi + 1) % 4]['len']
    front = sides[(bi + 2) % 4]
    # which of the two remaining sides is at u < 0 in this frame
    s1, s3 = sides[(bi + 1) % 4], sides[(bi + 3) % 4]
    u1 = np.dot(s1['mid'] - back['mid'], F.vec(1, 0))
    left, right = (s1, s3) if u1 < 0 else (s3, s1)
    return F, W, D, dict(back=back['exposed'], front=front['exposed'], left=left['exposed'], right=right['exposed'])


class Apartment:
    def __init__(self, rows, apt_id, seed):
        self.id = apt_id
        h = int(hashlib.sha256(f'{apt_id}:{seed}'.encode()).hexdigest()[:12], 16)
        self.rng = np.random.default_rng(h)
        self.seed = seed
        self.items = []
        self.notes = []
        self._prepare(rows)

    # ------------------------------------------------------------------------------------------- geometry
    def _prepare(self, rows):
        rng = self.rng
        polys = [r['geom'] for r in rows if r['type'] == 'area' and r['sub'] in INTERIOR]
        ang = dominant_angle(polys)
        allg = unary_union([r['geom'] for r in rows])
        cx, cy = allg.centroid.x, allg.centroid.y

        def tf(g):
            g = a_rotate(g, -ang, origin=(cx, cy), use_radians=True)
            return a_translate(g, -cx, -cy)

        for r in rows:
            r['g'] = tf(r['geom'])
        self.angle = ang
        areas = [r for r in rows if r['type'] == 'area']
        inter = [r for r in areas if r['sub'] in INTERIOR]
        outdoor = [r for r in areas if r['sub'] in OUTDOOR]
        self.windows = [r['g'] for r in rows if r['sub'] == 'WINDOW']
        # doors: which rooms they join
        doors = []
        for r in rows:
            if r['type'] != 'opening' or r['sub'] not in ('DOOR', 'ENTRANCE_DOOR'):
                continue
            g = r['g']
            gb = g.buffer(0.05)
            ins = [i for i, a in enumerate(inter) if gb.intersects(a['g'])]
            outs = [a for a in outdoor if gb.intersects(a['g'])]
            if r['sub'] == 'ENTRANCE_DOOR':
                kind = 'entrance'
            elif len(ins) >= 2:
                kind = 'inner'
            elif ins and outs:
                kind = 'balcony'
            else:
                kind = 'closed'
            doors.append(Door(g, kind, ins))
        # a store room behind one door is usually kept shut
        excluded = set()
        for i, a in enumerate(inter):
            if a['sub'] == 'STOREROOM':
                ds = [d for d in doors if d.kind == 'inner' and i in d.rooms]
                if len(ds) == 1 and rng.random() < 0.6:
                    ds[0].kind = 'closed'
                    excluded.add(i)
        cols = [r['g'] for r in rows if r['sub'] == 'COLUMN']
        parts = [a['g'] for i, a in enumerate(inter) if i not in excluded]
        parts += [d.poly for d in doors if d.kind == 'inner']
        floor = unary_union(parts).buffer(CLOSE_GAP, join_style='mitre').buffer(-CLOSE_GAP, join_style='mitre')
        if cols:
            floor = floor.difference(unary_union(cols))
        floor = snap(floor)
        if floor.geom_type == 'MultiPolygon':
            geoms = sorted(floor.geoms, key=lambda g: -g.area)
            self.notes.append(f'dropped {sum(g.area for g in geoms[1:]):.1f} m2 not connected by an inner door')
            floor = geoms[0]
        floor = snap(floor.buffer(0))
        self.floor = floor
        shapely.prepare(self.floor)
        self.floor_buf = floor.buffer(0.015)
        shapely.prepare(self.floor_buf)
        self._caches = {}
        self.rooms = []
        idmap = {}
        for i, a in enumerate(inter):
            if i in excluded:
                continue
            p = snap(a['g']).intersection(floor)
            if p.geom_type != 'Polygon':
                p = max(getattr(p, 'geoms', [p]), key=lambda g: g.area) if not p.is_empty else p
            if p.is_empty or p.area < 0.8:
                continue
            idmap[i] = len(self.rooms)
            self.rooms.append(Room(len(self.rooms), a['sub'], '', p, p.area))
        for d in doors:
            d.rooms = [idmap[i] for i in d.rooms if i in idmap]
        self.doors = [d for d in doors if d.rooms]
        self.open_doors = unary_union([d.poly for d in self.doors if d.kind == 'inner']) if any(
            d.kind == 'inner' for d in self.doors) else None
        # shafts and shut rooms inside the outline become solid blocks
        self.band = Polygon(floor.buffer(WALL_T, join_style='mitre').exterior).difference(floor)
        self.features = [r for r in rows if r['type'] == 'feature']
        self.feat_polys = [r['g'] for r in self.features]
        for room in self.rooms:
            room.runs, room.opens = self._runs(room.poly)
        self._doors()
        self._roles()

    def _runs(self, poly):
        """Wall runs along a room's boundary (outside is not floor) and open stretches (another room, no wall)."""
        poly = orient(poly.simplify(0.01), 1.0)
        runs, opens = [], []
        for ring in [poly.exterior] + list(poly.interiors):
            c = np.asarray(ring.coords)
            for a, b in zip(c[:-1], c[1:]):
                d = b - a
                L = float(np.hypot(*d))
                if L < 0.1:
                    continue
                t = d / L
                n = np.array([-t[1], t[0]])
                k = max(1, int(round(L / 0.05)))
                s = (np.arange(k) + 0.5) * L / k
                pts = a + np.outer(s, t) - n * 0.06
                inf = shapely.contains_xy(self.floor, pts[:, 0], pts[:, 1])
                ind = shapely.contains_xy(self.open_doors, pts[:, 0], pts[:, 1]) if self.open_doors else 0 * inf
                kind = np.where(~inf, 0, np.where(ind, 1, 2))
                i = 0
                while i < k:
                    j = i
                    while j + 1 < k and kind[j + 1] == kind[i]:
                        j += 1
                    s0 = 0.0 if i == 0 else i * L / k
                    s1 = L if j == k - 1 else (j + 1) * L / k
                    p0, p1 = a + t * s0, a + t * s1
                    if kind[i] == 0 and s1 - s0 >= 0.3:
                        q0 = p0 - t * 0.05 + n * 0.05
                        q1 = p1 + t * 0.05 + n * 0.05
                        runs.append(dict(p0=p0, p1=p1, t=t, n=n, len=s1 - s0,
                                         c0=not self.floor.contains(Point(q0)), c1=not self.floor.contains(Point(q1))))
                    elif kind[i] == 2 and s1 - s0 >= 0.4:
                        opens.append(dict(p0=p0, p1=p1, t=t, n=n, len=s1 - s0))
                    i = j + 1
        return runs, opens

    def _doors(self):
        for d in self.doors:
            r = d.poly.minimum_rotated_rectangle
            c = np.asarray(r.exterior.coords)[:4]
            e = [(c[i], c[(i + 1) % 4]) for i in range(4)]
            e.sort(key=lambda ab: -np.linalg.norm(ab[1] - ab[0]))
            d.width = float(np.linalg.norm(e[0][1] - e[0][0]))
            ctr = c.mean(axis=0)
            for a, b in e[:2]:
                mid = (a + b) / 2
                n = mid - ctr
                n /= np.linalg.norm(n) + 1e-9
                probe = Point(mid + n * 0.12)
                for rid in d.rooms:
                    if self.rooms[rid].poly.buffer(0.03).contains(probe):
                        d.faces[rid] = (a, b, n)
            if d.kind == 'inner' and len(d.faces) >= 2:
                rs = list(d.faces)
                rs.sort(key=lambda i: (-PRIVACY.get(self.rooms[i].sub, 0), self.rooms[i].area))
                d.swing = rs[0]
            elif d.kind == 'entrance' and d.faces:
                d.swing = next(iter(d.faces))
            for rid, (a, b, n) in d.faces.items():
                room = self.rooms[rid]
                t = (b - a) / (np.linalg.norm(b - a) + 1e-9)
                depth = 1.0 if d.kind == 'entrance' else 0.8
                zone = Polygon([a - t * 0.1, b + t * 0.1, b + t * 0.1 + n * depth, a - t * 0.1 + n * depth])
                room.keep.append(zone)
                room.anchors.append(('door', Polygon([a, b, b + n * 0.5, a + n * 0.5])))
                room.door_pts.append(((a + b) / 2 + n * 0.4, d.kind))
        for room in self.rooms:
            for o in room.opens:
                room.anchors.append(('open', Polygon([o['p0'], o['p1'], o['p1'] + o['n'] * 0.5,
                                                      o['p0'] + o['n'] * 0.5])))

    def leaves(self):
        """Open every inner door the way doors are left open: swung until the leaf rests against the wall it hangs in
        (stop at about 170 degrees) or against a wall across its swing, whichever it meets first; 90 degrees only when
        nothing stops it sooner. Of the two rooms and two hinge sides, take the one whose leaf and swing stay out of the
        other doors' approach zones and off the fittings and whose leaf ends closest to a wall; then the habit of
        swinging into the more private room."""
        zones = {id(d): [Polygon([a - (b - a) / (np.linalg.norm(b - a) + 1e-9) * 0.1, b + (b - a) /
                                  (np.linalg.norm(b - a) + 1e-9) * 0.1, b + n * 0.7, a + n * 0.7])
                         for a, b, n in d.faces.values()] for d in self.doors}
        fits_u = self.feat_union
        shapely.prepare(self.band)
        for d in self.doors:
            if d.kind not in ('inner', 'entrance') or not d.faces:
                continue
            others = unary_union([z for d2 in self.doors if d2 is not d for z in zones[id(d2)]])
            best = None
            rooms = [d.swing] if d.kind == 'entrance' else list(d.faces)
            for rid in rooms:
                a, b, n = d.faces[rid]
                for h, o in ((a, b), (b, a)):
                    th = self._leaf_stop(d, h, o, n) if d.kind == 'inner' else math.pi / 2
                    leaf, swing, part, L, udir = self._leaf_geom(d, h, o, n, th)
                    end = Point(h + L * (math.cos(th) * udir + math.sin(th) * n))
                    cost = 10 * swing.intersection(others).area + 20 * leaf.intersection(others).area
                    cost += 20 * swing.intersection(fits_u).area + 0.5 * (rid != d.swing)
                    cost += 1.5 * min(end.distance(self.band), 0.6) if d.kind == 'inner' else 0.0
                    cost += 2.0 * swing.difference(self.floor).area
                    cost += float(self.rng.uniform(0, 0.05))
                    if best is None or cost < best[0]:
                        best = (cost, rid, h, o, n, th)
            _, rid, h, o, n, th = best
            d.swing = rid
            leaf, swing, part, L, udir = self._leaf_geom(d, h, o, n, th)
            room = self.rooms[rid]
            room.keep.append(swing)
            if d.kind != 'inner':
                continue
            it = Item('door_leaf', f'open {math.degrees(th):.0f}', [part], leaf, room=rid, fixed=True)
            it.hinge = (h, udir, n)
            self.items.append(it)
            room.fps.append(leaf)
            d.leaf_arc = (h, udir, n, L, th)

    def _leaf_stop(self, d, h, o, n):
        """Largest opening angle in [90, 170] degrees at which the leaf touches no wall or fitting and its swing
        crosses no fitting."""
        for deg in range(170, 89, -4):
            th = math.radians(deg)
            leaf, swing, _, _, _ = self._leaf_geom(d, h, o, n, th)
            if leaf.intersection(self.band).area < 2e-4 and leaf.intersection(self.feat_union).area < 2e-4 \
                    and swing.intersection(self.feat_union).area < 2e-3 and self.floor_buf.contains(leaf):
                return th
        return math.pi / 2

    def _leaf_geom(self, d, h, o, n, th=math.pi / 2):
        """Leaf opened th from shut (0: across the opening, pi/2: square to the wall, pi: flat on the wall)."""
        L = d.width - 0.02
        udir = (o - h) / (np.linalg.norm(o - h) + 1e-9)
        dv = math.cos(th) * udir + math.sin(th) * n            # along the leaf, from the hinge
        tv = math.sin(th) * udir - math.cos(th) * n            # across it, the side the 4 cm thickness goes
        leaf = Polygon([h, h + L * dv, h + L * dv + 0.04 * tv, h + 0.04 * tv])
        c = h + 0.5 * L * dv + 0.02 * tv
        part = Part('box', float(c[0]), float(c[1]), math.atan2(dv[1], dv[0]), L, 0.04, 0.01, 2.0, 'door', True)
        arc = [h] + [h + (L + 0.05) * (math.cos(t) * udir + math.sin(t) * n) for t in np.linspace(0, th, 25)]
        return leaf, Polygon(arc).buffer(0), part, L, udir

    def _roles(self):
        living = {'LIVING_ROOM', 'LIVING_DINING', 'STUDIO', 'KITCHEN_DINING'}
        has_living = any(r.sub in living for r in self.rooms)
        rooms = sorted([r for r in self.rooms if r.sub in ('ROOM', 'BEDROOM')], key=lambda r: -r.area)
        if not has_living and rooms:
            rooms[0].role = 'living' if len(rooms) > 1 else 'studio'
            rooms = rooms[1:]
        elif has_living and not rooms:
            for r in self.rooms:
                if r.sub in ('LIVING_ROOM', 'LIVING_DINING'):
                    r.role = 'studio'
                    break
        for i, r in enumerate(rooms):
            r.role = 'bedroom' if i == 0 else ('bedroom2' if i == 1 and r.area >= 12 else 'kids')
        if len(rooms) >= 3 and self.rng.random() < 0.5:
            min(rooms[1:], key=lambda r: r.area).role = 'office'
        for r in self.rooms:
            if r.role:
                continue
            r.role = {'LIVING_ROOM': 'living', 'LIVING_DINING': 'living', 'STUDIO': 'studio', 'KITCHEN': 'kitchen',
                      'KITCHEN_DINING': 'kitchen', 'DINING': 'dining', 'CORRIDOR': 'hall', 'BATHROOM': 'bath',
                      'STOREROOM': 'store'}.get(r.sub, 'other')

    # ------------------------------------------------------------------------------------------- placing
    def room_of(self, geom):
        best, area = None, 0.0
        for r in self.rooms:
            a = r.poly.intersection(geom).area
            if a > area:
                best, area = r, a
        return best

    def add(self, item, room, anchors=None):
        item.room = room.rid
        self.items.append(item)
        room.fps.append(item.fp)
        for c in item.clear:
            room.keep.append(c)
        for a in (item.clear if item.access is None else item.access):
            room.anchors.append((item.kind, a))
        return item

    def _cache(self, room):
        key = (len(room.fps), len(room.keep), len(room.anchors))
        c = self._caches.get(room.rid)
        if c is None or c['key'] != key:
            c = dict(key=key, inside=room.poly.buffer(0.015), blk=unary_union(room.fps + room.keep),
                     occ=unary_union(room.fps + self.feat_fp_all),
                     obst=unary_union(room.fps + self.feat_fp_room[room.rid]),
                     walk=room.poly.union(unary_union([a for k, a in room.anchors if k in ('door', 'open')]))
                     .intersection(self.floor), before=None)
            for k in ('inside', 'blk', 'occ'):
                shapely.prepare(c[k])
            self._caches[room.rid] = c
        return c

    def fits(self, room, item):
        c = self._cache(room)
        fp = item.fp
        if not c['inside'].contains(fp) or not self.floor_buf.contains(fp):
            return False
        if c['blk'].intersects(fp) and fp.intersection(c['blk']).area > 2e-4:
            return False
        if self.feat_union.intersects(fp) and fp.intersection(self.feat_union).area > 2e-4:
            return False
        for z in item.clear:
            if z.difference(self.floor).area > 0.04 * z.area + 1e-3:
                return False
            if c['occ'].intersects(z) and z.intersection(c['occ']).area > 2e-4:
                return False
        if item.tall and any(fp.buffer(0.12).intersects(w) for w in self.windows):
            return False
        return True

    def _hits(self, c, extra_fp, anchors):
        obst = c['obst'].union(unary_union(extra_fp)) if extra_fp else c['obst']
        er = c['walk'].difference(obst).buffer(-WALK, join_style='mitre')
        comps = [g for g in getattr(er, 'geoms', [er]) if not g.is_empty]
        return [next((i for i, g in enumerate(comps) if g.intersects(a) and g.intersection(a).area > 0.004), -1)
                for a in anchors]

    def walk_ok(self, room, item):
        """People can still get from the door to every zone they need (0.5 m wide walkways)."""
        c = self._cache(room)
        anchors = [a for _, a in room.anchors]
        if c['before'] is None:
            c['before'] = self._hits(c, [], anchors)
        before = c['before']
        after = self._hits(c, [item.fp], anchors + list(item.clear if item.access is None else item.access))
        if not before:
            return True
        main_b, main_a = before[0], after[0]
        if main_a < 0:
            return main_b < 0
        for hb, ha in zip(before, after):
            if hb == main_b and hb >= 0 and ha != main_a:
                return False
        return all(h == main_a for h in after[len(before):])

    def try_wall(self, room, width, build, score, step=0.1, gap=0.02, tries=60, along=None):
        cands = []
        for run in room.runs:
            L = run['len']
            if L < width + 0.01:
                continue
            lo, hi = (gap if run['c0'] else 0.0), L - width - (gap if run['c1'] else 0.0)
            offs = [(L - width) / 2] if hi < lo else sorted(set(np.r_[np.arange(lo, hi, step), hi].round(3)))
            yaw = math.atan2(run['n'][1], run['n'][0]) - math.pi / 2
            for o in offs:
                c = run['p0'] + run['t'] * (o + width / 2) + run['n'] * 0.02
                F = Frame(c[0], c[1], yaw)
                ctx = dict(run=run, o=o, width=width, F=F,
                           corner=(o <= gap + 1e-3 and run['c0']) or (o >= L - width - gap - 1e-3 and run['c1']),
                           at_start=o <= gap + 1e-3, at_end=o >= L - width - gap - 1e-3)
                it = build(F, ctx)
                if it is None or not self.fits(room, it):
                    continue
                cands.append((score(it, ctx) + float(self.rng.normal(0, 0.25)), len(cands), it))
        cands.sort(key=lambda x: -x[0])
        for _, _, it in cands[:tries]:
            if self.walk_ok(room, it):
                return it
        return None

    def try_free(self, room, build, score, step=0.15, tries=60):
        minx, miny, maxx, maxy = room.poly.bounds
        cands = []
        for x in np.arange(minx + 0.3, maxx - 0.3, step):
            for y in np.arange(miny + 0.3, maxy - 0.3, step):
                for yaw in (0.0, math.pi / 2):
                    F = Frame(x, y, yaw)
                    it = build(F)
                    if it is None or not self.fits(room, it):
                        continue
                    cands.append((score(it, F) + float(self.rng.normal(0, 0.25)), len(cands), it))
        cands.sort(key=lambda x: -x[0])
        for _, _, it in cands[:tries]:
            if self.walk_ok(room, it):
                return it
        return None

    def door_dist(self, room, pt):
        if not room.door_pts:
            return 3.0
        return min(float(np.linalg.norm(np.asarray(pt) - p)) for p, _ in room.door_pts)

    def depth_ahead(self, room, F, v0, lim=6.0):
        occ = unary_union(room.fps + self.feat_fp_room[room.rid])
        for k in range(int(lim / 0.1)):
            p = Point(F.pt(0.0, v0 + 0.1 * (k + 1)))
            if not self.floor.contains(p) or occ.contains(p):
                return 0.1 * k
        return lim

    def near_window(self, geom, d=0.25):
        return any(geom.distance(w) < d for w in self.windows)

    # ------------------------------------------------------------------------------------------- fittings
    def fittings(self):
        rng = self.rng
        self.feat_fp_all = []
        self.feat_fp_room = {r.rid: [] for r in self.rooms}
        polys = []
        for f in self.features:
            g = f['g'].intersection(self.floor)
            if g.is_empty or g.area < 0.03:
                continue
            g = max(getattr(g, 'geoms', [g]), key=lambda x: x.area)
            polys.append((f, g))
        allp = [g for _, g in polys]
        for f, g in polys:
            room = self.room_of(g)
            if room is None:
                continue
            others = [o for o in allp if o is not g]
            F, W, D, ex = mrr_frame(g, self.floor, others, 'short' if f['sub'] == 'TOILET' else 'long')
            sub = f['sub']
            it = self._fitting(sub, F, W, D, ex, f.get('h', 0.9), rng)
            if it is None:
                continue
            it.fixed = True
            it.room = room.rid
            self.items.append(it)
            self.feat_fp_all.append(it.fp)
            self.feat_fp_room[room.rid].append(it.fp)
            # people must reach the front of a fitting
            if sub in ('KITCHEN', 'BATHTUB', 'TOILET', 'SINK', 'WASHING_MACHINE', 'BUILT_IN_FURNITURE', 'SHOWER'):
                depth = {'KITCHEN': 0.9, 'BUILT_IN_FURNITURE': 0.7, 'WASHING_MACHINE': 0.7}.get(sub, 0.55)
                zone = F.rect(-W / 2, D, W / 2, D + depth).intersection(room.poly)
                if ex['front'] and zone.area > 0.05:
                    room.keep.append(zone)
                    room.anchors.append((sub.lower(), zone))
        self.fitting_items = [i for i in self.items if i.fixed and i.kind != 'door_leaf']
        # one sink and one hob per kitchen: the sink on the longest counter, the hob on the next one (or beside it)
        ks = sorted([i for i in self.fitting_items if i.kind == 'kitchen' and i.top[2] >= 0.5],
                    key=lambda i: -i.top[1])
        if ks:
            F, W, D = ks[0].top
            if len(ks) > 1 and ks[1].top[1] >= 0.6:
                ks[0].parts.append(F.box(-0.25, 0.1, 0.25, 0.5, 0.90, 0.905, 'metal', collide=False))
                F, W, D = ks[1].top
                hob_u = 0.0
            else:
                ks[0].parts.append(F.box(-W / 4 - 0.25, 0.1, -W / 4 + 0.25, 0.5, 0.90, 0.905, 'metal', collide=False))
                hob_u = W / 4 if W >= 1.8 else None
            if hob_u is not None:
                for du in (-0.13, 0.13):
                    for dv in (0.17, 0.43):
                        ks[0 if len(ks) == 1 or ks[1].top[1] < 0.6 else 1].parts.append(
                            F.cyl(hob_u + du, dv, 0.09, 0.90, 0.905, 'black', collide=False))
        self.feat_union = unary_union(self.feat_fp_all)
        shapely.prepare(self.feat_union)

    def _fitting(self, sub, F, W, D, ex, h, rng):
        if sub == 'KITCHEN':
            ul = -W / 2 + (0.06 if ex['left'] else 0.0)
            ur = W / 2 - (0.06 if ex['right'] else 0.0)
            vb = 0.06 if ex['back'] else 0.0
            vf = D - (0.06 if ex['front'] else 0.0)
            p = [F.box(ul, vb, ur, vf, 0.0, 0.12, 'kick'), F.box(-W / 2, 0, W / 2, D, 0.12, 0.86, 'white'),
                 F.box(-W / 2, 0, W / 2, D, 0.86, 0.90, 'worktop')]
            it = Item('kitchen', 'units, 12 cm plinth set back 6 cm', p, F.rect(-W / 2, 0, W / 2, D))
            it.top = (F, W, D)
            return it
        if sub == 'BATHTUB':
            p = [F.box(-W / 2, 0, W / 2, D, 0.0, 0.58, 'ceramic'),
                 F.box(-W / 2 + 0.08, 0.08, W / 2 - 0.08, D - 0.08, 0.58, 0.585, 'basin', collide=False)]
            return Item('bathtub', 'panelled', p, F.rect(-W / 2, 0, W / 2, D))
        if sub == 'SHOWER':
            v = pick(rng, ['enclosure', 'walk-in', 'tray'], p=[0.4, 0.35, 0.25])
            p = []
            if v != 'walk-in':
                p.append(F.box(-W / 2, 0, W / 2, D, 0.0, 0.04 if v == 'enclosure' else 0.05, 'ceramic'))
            if v == 'enclosure':
                sides = [('front', (-W / 2, D - 0.01, W / 2, D)), ('left', (-W / 2, 0, -W / 2 + 0.01, D)),
                         ('right', (W / 2 - 0.01, 0, W / 2, D))]
                for s, (u0, v0, u1, v1) in sides:
                    if ex[s]:
                        p.append(F.box(u0, v0, u1, v1, 0.04, 2.0, 'glass'))
                fp = F.rect(-W / 2, 0, W / 2, D)
            elif v == 'walk-in':
                L = max(0.4, W - 0.6)
                p.append(F.box(-W / 2, D - 0.01, -W / 2 + L, D, 0.0, 2.0, 'glass'))
                fp = F.rect(-W / 2, D - 0.01, -W / 2 + L, D)
            else:
                p.append(F.cyl(W / 2 - 0.08, D - 0.08, 0.07, 0.07, 1.9, 'curtain'))
                fp = F.rect(-W / 2, 0, W / 2, D)
            return Item('shower', v, p, fp)
        if sub == 'TOILET':
            # its long side runs from the wall into the room
            v = pick(rng, ['wall-hung', 'floor'], p=[0.65, 0.35])
            G = F
            p = [G.box(-0.18, 0.02, 0.18, D, 0.30, 0.42, 'ceramic')]
            if v == 'floor':
                p += [G.box(-0.11, 0.06, 0.11, D - 0.12, 0.0, 0.30, 'ceramic'), G.box(-0.2, 0, 0.2, 0.18, 0.42, 0.8,
                                                                                    'ceramic')]
            else:
                p.append(G.box(-0.12, 0.0, 0.12, 0.02, 0.9, 1.1, 'metal', collide=False))
            return Item('toilet', v, p, F.rect(-W / 2, 0, W / 2, D))
        if sub == 'SINK':
            v = pick(rng, ['basin', 'vanity, hung', 'vanity, floor'], p=[0.4, 0.35, 0.25])
            wood = pick(rng, ['white', 'oak', 'grey'])
            p = [F.box(-W / 2, 0, W / 2, D, 0.70, 0.86, 'ceramic')]
            if v == 'vanity, hung':
                p.append(F.box(-W / 2, 0, W / 2, D - 0.03, 0.30, 0.70, wood))
            elif v == 'vanity, floor':
                p.append(F.box(-W / 2, 0, W / 2, D - 0.03, 0.0, 0.70, wood))
            else:
                p.append(F.cyl(0, 0.08, 0.03, 0.45, 0.70, 'metal', collide=False))
            return Item('sink', v, p, F.rect(-W / 2, 0, W / 2, D))
        if sub == 'WASHING_MACHINE':
            top = 1.70 if h >= 1.2 else 0.85
            p = [F.box(-W / 2, 0, W / 2, D, 0.0, top, 'white'),
                 F.cyl(0, D, 0.17, 0.25, 0.6, 'metal', collide=False)]
            return Item('washing_machine', 'stacked dryer' if top > 1 else 'single', p, F.rect(-W / 2, 0, W / 2, D))
        if sub == 'BUILT_IN_FURNITURE':
            vf = D - (0.05 if ex['front'] else 0.0)
            p = [F.box(-W / 2, 0, W / 2, vf, 0.0, 0.12, 'kick'), F.box(-W / 2, 0, W / 2, D, 0.12, 2.1, 'white')]
            return Item('built_in', 'cupboard, 12 cm plinth', p, F.rect(-W / 2, 0, W / 2, D))
        return None

    # ------------------------------------------------------------------------------------------- furniture
    def furnish(self):
        rng = self.rng
        self.clutter = int(rng.choice(3, p=[0.3, 0.5, 0.2]))
        order = ['living', 'studio', 'bedroom', 'bedroom2', 'kids', 'office', 'kitchen', 'dining', 'hall', 'bath',
                 'store']
        for role in order:
            for room in sorted([r for r in self.rooms if r.role == role], key=lambda r: -r.area):
                getattr(self, f'f_{role}')(room)
        self.dock()

    def kitchen_dist(self, room, geom):
        ks = [i.fp for i in self.fitting_items if i.kind == 'kitchen']
        return min((geom.distance(k) for k in ks), default=4.0)

    def f_living(self, room, dining=None):
        rng = self.rng
        a = room.area
        if dining is None:
            elsewhere = any(r.sub in ('KITCHEN_DINING', 'DINING') or (r.role == 'kitchen' and r.area >= 9)
                            for r in self.rooms if r is not room)
            dining = room.sub in ('LIVING_DINING', 'KITCHEN_DINING') or any(
                i.kind == 'kitchen' and i.room == room.rid for i in self.fitting_items) or a >= 30 or (
                a >= 14 and not elsewhere)
        W = 2.3 if a >= 22 else (2.0 if a >= 15 else 1.7)
        chaise = 0
        if a >= 26 and rng.random() < 0.45:
            chaise = int(pick(rng, [-1, 1]))
        variant = pick(rng, ['legs', 'low', 'skirt'], p=[0.5, 0.3, 0.2])

        def build(F, ctx):
            return mk_sofa(F, rng, W, variant, chaise)

        def score(it, ctx):
            F = ctx['F']
            depth = self.depth_ahead(room, F, 0.92)
            s = min(depth, 4.2) - (6 if depth < 2.3 else 0)
            s += 0.4 * min(self.door_dist(room, F.pt(0, 0.4)), 3.0)
            s -= 1.2 * (self.kitchen_dist(room, it.fp) < 1.2)
            s -= 0.6 * abs(ctx['o'] + W / 2 - ctx['run']['len'] / 2) / max(ctx['run']['len'], 1)
            return s
        sofa = None
        for w in (W, W - 0.3, 1.6):
            W = w
            sofa = self.try_wall(room, W, build, score)
            if sofa:
                break
        if sofa:
            Fs = self._frame_of(sofa, W)
            self.add(sofa, room, sofa.clear)
            self._sofa_group(room, sofa, Fs, W, chaise)
        if dining:
            self.dining(room)
        self.extras_living(room)

    def _frame_of(self, item, W):
        # recover the frame from the sofa base (first part)
        b = item.parts[0]
        F0 = Frame(b.x, b.y, b.yaw)
        return F0.sub(0, -0.46)

    def _sofa_group(self, room, sofa, Fs, W, chaise):
        rng = self.rng
        # coffee table in front of the sofa
        tw = round(min(1.2, 0.55 * W) / 0.1) * 0.1
        cv = pick(rng, ['legs', 'solid', 'round'], p=[0.5, 0.25, 0.25])
        for gap in (0.42, 0.38):
            G = Fs.sub(0.0 if not chaise else -chaise * 0.25, 0.92 + gap)
            ct = mk_coffee_table(G, rng, 0.8 if cv == 'round' else tw, 0.8 if cv == 'round' else 0.6, cv)
            if self.fits(room, ct) and self.walk_ok(room, ct):
                self.add(ct, room)
                break
        # TV unit on the wall facing the sofa
        n_s = Fs.vec(0, 1)
        best = None
        for run in room.runs:
            if np.dot(run['n'], n_s) > -0.97:
                continue
            base = np.array(Fs.pt(0, 0))
            dist = float(np.dot(run['p0'] - base, n_s))
            if not 2.0 <= dist <= 4.8:
                continue
            o = float(np.dot(base - run['p0'], run['t']))
            tvw = 1.8 if run['len'] >= 2.2 else 1.4
            o = min(max(o - tvw / 2, 0.02), run['len'] - tvw - 0.02)
            if o < 0:
                continue
            c = run['p0'] + run['t'] * (o + tvw / 2) + run['n'] * 0.02
            yaw = math.atan2(run['n'][1], run['n'][0]) - math.pi / 2
            v = pick(rng, ['wall', 'legs', 'solid'], p=[0.35, 0.35, 0.3])
            tv = mk_cabinet(Frame(c[0], c[1], yaw), rng, 'tv_unit', tvw, 0.40, 0.48, v, clear=0.5)
            if self.fits(room, tv) and self.walk_ok(room, tv):
                if best is None or dist < best[0]:
                    best = (dist, tv)
        if best:
            self.add(best[1], room)
        # armchair at the free end of the coffee table, facing it
        if room.area >= 18 and rng.random() < 0.6:
            for side in ((1, -1) if rng.random() < 0.5 else (-1, 1)):
                if side == chaise:
                    continue
                G = Fs.sub(side * (W / 2 + 0.55), 0.92 + 0.42 + 0.3, side * math.pi / 2)
                ac = mk_armchair(G.sub(0, -0.42), rng, pick(rng, ['legs', 'solid']))
                if self.fits(room, ac) and self.walk_ok(room, ac):
                    self.add(ac, room, ac.clear)
                    break
        # floor lamp beside the sofa
        for side in (1, -1):
            if side == chaise:
                continue
            lamp = mk_floor_lamp(Fs.sub(side * (W / 2 + 0.2), 0.25))
            if self.fits(room, lamp) and self.walk_ok(room, lamp):
                self.add(lamp, room)
                break

    def dining(self, room):
        rng = self.rng
        a = room.area
        chair_v = pick(rng, ['legs', 'cantilever'], p=[0.75, 0.25])
        options = []
        if a >= 24:
            options += [('rect', 1.8, 0.9, 3), ('rect', 1.6, 0.9, 2)]
        if a >= 14:
            options += [('rect', 1.4, 0.8, 2), ('round', 1.1, 1.1, 0)]
        options += [('rect', 1.2, 0.8, 2), ('wall', 1.1, 0.7, 2)]
        if rng.random() < 0.3:
            options.insert(0, ('round', 1.1, 1.1, 0))
        for shape, W, D, n in options:
            if shape == 'wall':
                def build(F, ctx, W=W, D=D, n=n):
                    return mk_dining(F.sub(0, D / 2), rng, 'wall', W, D, n, chair_v)

                def score(it, ctx):
                    return -0.5 * self.kitchen_dist(room, it.fp) + 0.5 * self.near_window(it.fp, 1.0)
                it = self.try_wall(room, W, build, score)
            else:
                def build(F, W=W, D=D, n=n, shape=shape):
                    return mk_dining(F, rng, shape, W, D, n, chair_v)

                def score(it, F):
                    s = -0.5 * min(self.kitchen_dist(room, it.fp), 4.0)
                    s += 0.6 * self.near_window(it.fp, 1.2)
                    s += 0.15 * min(self.door_dist(room, (F.x, F.y)), 3.0)
                    return s
                it = self.try_free(room, build, score)
            if it:
                self.add(it, room, it.clear)
                return it
        return None

    def extras_living(self, room):
        rng = self.rng
        # a bookshelf or sideboard on a free wall
        kind = pick(rng, ['bookshelf', 'sideboard'])
        if kind == 'bookshelf':
            W, D, H = pick(rng, [0.8, 1.2, 1.6]), 0.33, 1.9
        else:
            W, D, H = pick(rng, [1.4, 1.6, 1.8]), 0.45, 0.75
        v = 'solid' if kind == 'bookshelf' else pick(rng, ['legs', 'solid', 'wall'])

        def build(F, ctx):
            return mk_cabinet(F, rng, kind, W, D, H, v, tall=kind == 'bookshelf')

        def score(it, ctx):
            return 0.3 * ctx['corner'] + 0.2 * min(self.door_dist(room, it.fp.centroid.coords[0]), 3.0)
        it = self.try_wall(room, W, build, score)
        if it:
            self.add(it, room, it.clear)
        self.plants(room, 1 + int(rng.random() < 0.5))

    def plants(self, room, n):
        rng = self.rng
        for _ in range(n):
            def build(F, ctx):
                return mk_plant(F.sub(0, 0.25), rng) if ctx['corner'] else None

            def score(it, ctx):
                return 1.0 * self.near_window(it.fp, 0.6)
            it = self.try_wall(room, 0.5, build, score, step=0.25)
            if it:
                self.add(it, room)

    def f_studio(self, room):
        self.f_bedroom(room, studio=True)
        self.f_living(room, dining=True)

    def f_dining(self, room):
        self.dining(room)
        W = pick(self.rng, [1.4, 1.6, 1.8])
        it = self.try_wall(room, W, lambda F, c: mk_cabinet(F, self.rng, 'sideboard', W, 0.45, 0.8,
                                                             pick(self.rng, ['legs', 'solid'])),
                           lambda it, c: 0.0)
        if it:
            self.add(it, room, it.clear)

    def f_bedroom(self, room, studio=False):
        rng = self.rng
        role = room.role
        if studio:
            w = 1.4 if room.area >= 24 else 0.9
        elif role == 'bedroom':
            w = 1.6 if room.area >= 12 else (1.4 if room.area >= 9.5 else 0.9)
        elif role == 'bedroom2':
            w = 1.4
        else:
            w = 0.9
        bv = pick(rng, ['legs', 'solid'], p=[0.55, 0.45])
        bed = None
        if w > 1.0:
            W = w + 0.10

            def build(F, ctx):
                it = mk_bed(F, rng, w, bv)
                it.clear = [F.rect(-W / 2 - 0.55, 0.45, -W / 2, 2.1), F.rect(W / 2, 0.45, W / 2 + 0.55, 2.1),
                            F.rect(-W / 2, 2.1, W / 2, 2.7)]
                return it

            def score(it, ctx):
                F = ctx['F']
                s = -1.5 * abs(ctx['o'] + W / 2 - ctx['run']['len'] / 2) / max(ctx['run']['len'], 1)
                s += 0.4 * min(self.door_dist(room, F.pt(0, 1.0)), 3.0)
                s -= 0.4 * self.near_window(F.rect(-W / 2, 0, W / 2, 0.1), 0.15)
                return s
            bed = self.try_wall(room, W, build, score)
            if bed:
                self.add(bed, room, bed.clear)
                F = Frame(*self._bed_frame(bed))
                for side in (-1, 1):
                    ns = mk_nightstand(F.sub(side * (W / 2 + 0.255), 0.0), rng, pick(rng, ['legs', 'solid']))
                    if self.fits(room, ns) and self.walk_ok(room, ns):
                        self.add(ns, room)
        if bed is None:
            # single bed with its long side along a wall, head in a corner when it can
            def build(F, ctx):
                head = -1 if ctx['at_start'] else 1
                B = F.sub(head * 1.05, 0.5, head * math.pi / 2)
                it = mk_bed(B, rng, 0.9, bv)
                it.clear = [F.rect(-1.05, 1.0, 1.05, 1.6)]
                return it

            def score(it, ctx):
                return 1.5 * ctx['corner'] + 0.3 * min(self.door_dist(room, it.fp.centroid.coords[0]), 3.0)
            bed = self.try_wall(room, 2.1, build, score)
            if bed:
                self.add(bed, room, bed.clear)
            else:
                self.notes.append(f'no bed fits in room {room.rid} ({room.role}, {room.area:.1f} m2)')
        # wardrobe: the widest that fits, near the door or in a corner
        for W in (2.4, 2.0, 1.6, 1.2, 1.0):
            def build(F, ctx, W=W):
                return mk_wardrobe(F, rng, W)

            def score(it, ctx):
                return 0.8 * ctx['corner'] - 0.2 * min(self.door_dist(room, it.fp.centroid.coords[0]), 3.0)
            it = self.try_wall(room, W, build, score)
            if it:
                self.add(it, room, it.clear)
                break
        if studio:
            return
        if role in ('kids', 'office') or room.area >= 15:
            self.desk(room)
        if role == 'office':
            it = self.try_wall(room, 1.2, lambda F, c: mk_cabinet(F, rng, 'bookshelf', 1.2, 0.33, 1.9, 'solid',
                                                                   tall=True), lambda it, c: 0.3 * c['corner'])
            if it:
                self.add(it, room, it.clear)
        elif rng.random() < 0.5:
            W = pick(rng, [0.8, 1.0, 1.2])
            it = self.try_wall(room, W, lambda F, c: mk_cabinet(F, rng, 'dresser', W, 0.48, 0.8,
                                                                 pick(rng, ['legs', 'solid'])), lambda it, c: 0.0)
            if it:
                self.add(it, room, it.clear)
        if role == 'kids':
            self.toys(room)
        if self.clutter >= 1 and rng.random() < 0.4:
            self.loose(room, 'laundry_basket', lambda F: mk_simple(
                F, 'laundry_basket', 'round', [F.cyl(0, 0.24, 0.22, 0.0, 0.55, 'basket')], F.circle(0, 0.24, 0.23)),
                corner=True)

    f_bedroom2 = f_bedroom
    f_kids = f_bedroom
    f_office = f_bedroom

    def _bed_frame(self, bed):
        b = bed.parts[0]          # headboard: centre at v = 0.025
        F = Frame(b.x, b.y, b.yaw)
        x, y = F.pt(0, -0.025)
        return x, y, b.yaw

    def desk(self, room):
        rng = self.rng
        W = pick(rng, [1.2, 1.4, 1.6]) if room.area >= 11 else 1.0
        D = 0.6 if W <= 1.2 else 0.7
        v = pick(rng, ['legs', 'panels', 'pedestal'])

        def build(F, ctx):
            return mk_desk(F, rng, W, D, v)

        def score(it, ctx):
            return 1.0 * self.near_window(ctx['F'].rect(-W / 2, 0, W / 2, 0.1), 0.2) + 0.3 * ctx['corner']
        it = self.try_wall(room, W, build, score)
        if it:
            self.add(it, room, it.clear)

    def toys(self, room):
        rng = self.rng
        if rng.random() < 0.5:
            self.loose(room, 'bean_bag', lambda F: mk_simple(
                F, 'bean_bag', 'round', [F.cyl(0, 0.4, 0.38, 0.0, 0.55, pick(rng, ['toy_r', 'toy_b', 'grey']))],
                F.circle(0, 0.4, 0.39)), corner=True)
        if self.clutter == 0:
            return
        n = int(rng.integers(2, 4 + 2 * self.clutter))
        for _ in range(n):
            w, d, h = float(rng.uniform(0.08, 0.22)), float(rng.uniform(0.08, 0.18)), float(rng.uniform(0.04, 0.08))
            mat = pick(rng, ['toy_r', 'toy_y', 'toy_b'])
            self.loose_free(room, lambda F, w=w, d=d, h=h, mat=mat: mk_simple(
                F, 'toy', f'{w:.2f}x{d:.2f}x{h:.2f}', [F.box(-w / 2, -d / 2, w / 2, d / 2, 0.0, h, mat)],
                F.rect(-w / 2, -d / 2, w / 2, d / 2)))

    def loose(self, room, kind, build, corner=False, width=0.5):
        def b(F, ctx):
            return build(F) if (ctx['corner'] or not corner) else None
        it = self.try_wall(room, width, b, lambda it, c: 0.0, step=0.2)
        if it:
            self.add(it, room)
        return it

    def loose_free(self, room, build):
        rng = self.rng
        minx, miny, maxx, maxy = room.poly.bounds
        for _ in range(60):
            x, y = rng.uniform(minx, maxx), rng.uniform(miny, maxy)
            it = build(Frame(x, y, float(rng.uniform(0, math.pi))))
            if self.fits(room, it):
                self.add(it, room)
                return it
        return None

    def f_kitchen(self, room):
        rng = self.rng
        has_dining = any(r.role in ('dining',) or r.sub in ('LIVING_DINING',) for r in self.rooms)
        if room.sub == 'KITCHEN_DINING' or (room.area >= 9 and not has_dining):
            self.dining(room)
        it = self.loose(room, 'bin', lambda F: mk_simple(F, 'bin', 'pedal bin', [F.box(-0.16, 0, 0.16, 0.42, 0.0, 0.65,
                                                                                         'metal')],
                                                          F.rect(-0.16, 0, 0.16, 0.42)), width=0.32)
        if self.clutter >= 1 and rng.random() < 0.3:
            self.loose(room, 'pet_bowls', lambda F: mk_simple(
                F, 'pet_bowls', 'two bowls on a mat', [F.box(-0.22, 0.02, 0.22, 0.30, 0.0, 0.004, 'mat', False),
                                                       F.cyl(-0.1, 0.16, 0.08, 0.0, 0.06, 'bowl'),
                                                       F.cyl(0.1, 0.16, 0.08, 0.0, 0.06, 'bowl')],
                F.rect(-0.22, 0.02, 0.22, 0.30)), width=0.45)

    def f_hall(self, room):
        rng = self.rng
        ent = [p for p, k in room.door_pts if k == 'entrance']
        ref = ent[0] if ent else (room.door_pts[0][0] if room.door_pts else np.array(room.poly.centroid.coords[0]))

        def near(it, ctx):
            return -0.6 * float(np.linalg.norm(np.asarray(it.fp.centroid.coords[0]) - ref))
        W = pick(rng, [0.8, 1.0, 1.2])
        v = pick(rng, ['legs', 'solid', 'wall'])
        it = self.try_wall(room, W, lambda F, c: mk_cabinet(F, rng, 'shoe_cabinet', W, 0.32, 0.95, v, clear=0.6), near)
        if it:
            self.add(it, room, it.clear)
        if ent:
            n_pairs = {0: 1, 1: 2, 2: 4}[self.clutter]
            for _ in range(n_pairs):
                hgt = float(rng.uniform(0.06, 0.12))
                mat = pick(rng, ['shoe', 'shoe2', 'shoe3'])
                sb = self.try_wall(room, 0.24, lambda F, c, h=hgt, m=mat: mk_simple(
                    F, 'shoes', f'pair, {h:.2f} high', [F.box(-0.115, 0.0, -0.01, 0.28, 0.0, h, m),
                                                       F.box(0.01, 0.0, 0.115, 0.28, 0.0, h, m)],
                    F.rect(-0.12, 0.0, 0.12, 0.28)), near, step=0.1)
                if sb:
                    self.add(sb, room)
        if rng.random() < 0.5:
            self.loose(room, 'coat_stand', lambda F: mk_simple(
                F, 'coat_stand', 'disc base', [F.cyl(0, 0.25, 0.22, 0.0, 0.03, 'black'),
                                               F.cyl(0, 0.25, 0.02, 0.03, 1.75, 'black'),
                                               F.cyl(0, 0.25, 0.25, 1.5, 1.75, 'charcoal', collide=False)],
                F.circle(0, 0.25, 0.23)), corner=True)
        if self.clutter >= 1 and rng.random() < 0.5:
            self.loose(room, 'umbrella_stand', lambda F: mk_simple(
                F, 'umbrella_stand', 'round', [F.cyl(0, 0.13, 0.11, 0.0, 0.5, 'metal')], F.circle(0, 0.13, 0.12)),
                width=0.26)
        if self.clutter == 2:
            self.loose(room, 'bag', lambda F: mk_simple(
                F, 'bag', 'on the floor', [F.box(-0.2, 0.0, 0.2, 0.16, 0.0, 0.3, 'bag')], F.rect(-0.2, 0, 0.2, 0.16)),
                width=0.4)

    def f_bath(self, room):
        rng = self.rng
        toilets = [i for i in self.fitting_items if i.kind == 'toilet' and i.room == room.rid]
        if toilets and rng.random() < 0.7:
            t = toilets[0]
            b = t.parts[0]
            F = Frame(b.x, b.y, b.yaw).sub(0, -0.02 - (b.sy / 2))
            for side in (1, -1):
                br = mk_simple(F, 'toilet_brush', 'holder', [F.cyl(side * 0.30, 0.08, 0.05, 0.0, 0.38, 'white')],
                               F.circle(side * 0.30, 0.08, 0.055))
                if self.fits(room, br):
                    self.add(br, room)
                    break
        if rng.random() < 0.4:
            self.loose(room, 'scale', lambda F: mk_simple(
                F, 'scale', '3 cm', [F.box(-0.15, 0.02, 0.15, 0.32, 0.0, 0.03, 'glass')], F.rect(-0.15, 0.02, 0.15, 0.32)),
                width=0.3)
        if self.clutter >= 1 and rng.random() < 0.5:
            self.loose(room, 'laundry_basket', lambda F: mk_simple(
                F, 'laundry_basket', 'round', [F.cyl(0, 0.22, 0.2, 0.0, 0.55, 'basket')], F.circle(0, 0.22, 0.21)),
                corner=True)

    def f_store(self, room):
        rng = self.rng
        for W in (1.6, 1.2, 0.8):
            it = self.try_wall(room, W, lambda F, c, W=W: mk_cabinet(F, rng, 'shelves', W, 0.40, 1.9, 'solid',
                                                                      tall=False, clear=0.5),
                               lambda it, c: 0.5 * c['corner'])
            if it:
                self.add(it, room, it.clear)

    def f_other(self, room):
        pass

    def dock(self):
        """Charging dock against a wall in the living room or hall, 1 m clear in front; the robot starts in front."""
        rng = self.rng
        for role in ('living', 'studio', 'hall', 'dining', 'kitchen', 'bedroom'):
            for room in sorted([r for r in self.rooms if r.role == role], key=lambda r: -r.area):
                def build(F, ctx):
                    return Item('dock', 'charging dock', [F.box(-0.085, 0, 0.085, 0.12, 0.0, 0.10, 'dock')],
                                F.rect(-0.085, 0, 0.085, 0.12),
                                [F.rect(-0.45, 0.12, 0.45, 1.1), F.rect(-0.45, 0.0, -0.085, 0.12),
                                 F.rect(0.085, 0.0, 0.45, 0.12)], access=[F.rect(-0.45, 0.12, 0.45, 1.1)])

                def score(it, ctx):
                    return 0.3 * min(self.door_dist(room, ctx['F'].pt(0, 0.5)), 2.5)
                it = self.try_wall(room, 0.17, build, score, step=0.1)
                if it:
                    self.add(it, room, it.clear)
                    b = it.parts[0]
                    F = Frame(b.x, b.y, b.yaw).sub(0, -0.06)
                    x, y = F.pt(0, 0.12 + ROBOT_R + 0.03)
                    self.spawn = (x, y, F.yaw + math.pi / 2)
                    self.dock_room = room.rid
                    return
        raise RuntimeError('no place for the dock')


    # ------------------------------------------------------------------------------------------- a day later
    MOVABLE = ('toy', 'shoes', 'bag', 'laundry_basket', 'bean_bag', 'pet_bowls', 'scale', 'umbrella_stand',
               'coat_stand', 'floor_lamp', 'bin')

    def lidar_occ(self, pred=lambda p: p.lidar, walls=True):
        """Map cells the current parts that satisfy pred cover (by default: what the LiDAR plane hits, walls too)."""
        X, Y, fx, fy, nx, ny, k, wall = self._grid
        lid = wall.copy() if walls else np.zeros_like(wall)
        for it in self.items:
            for p in it.parts:
                if not pred(p):
                    continue
                g = p.footprint()
                b = g.bounds
                i0, i1 = max(0, int((b[0] - self.ox) / FINE) - 1), min(fx, int((b[2] - self.ox) / FINE) + 2)
                j0, j1 = max(0, int((b[1] - self.oy) / FINE) - 1), min(fy, int((b[3] - self.oy) / FINE) + 2)
                if i1 <= i0 or j1 <= j0:
                    continue
                msk = shapely.contains_xy(g, X[j0:j1, i0:i1], Y[j0:j1, i0:i1])
                if not msk.any():
                    cx = min(max(int((g.centroid.x - self.ox) / FINE), 0), fx - 1)
                    cy = min(max(int((g.centroid.y - self.oy) / FINE), 0), fy - 1)
                    msk[min(max(cy - j0, 0), msk.shape[0] - 1), min(max(cx - i0, 0), msk.shape[1] - 1)] = True
                lid[j0:j1, i0:i1] |= msk
        return lid.reshape(ny, k, nx, k).any(axis=(1, 3))

    def day2(self, seed):
        """The same flat a day later, against the day-1 map: dining and desk chairs pulled out or pushed in, shoes,
        toys, bags, baskets, lamps and bins moved, about a third of the open doors half shut. Each move is kept only
        if it hits no wall and no other piece (at robot height) and stays on the floor."""
        from shapely.strtree import STRtree
        rng = np.random.default_rng(seed)
        moves = []

        def low(parts):
            return [q.footprint() for q in parts if q.collide and q.z0 < 0.25]

        def moved(parts, pivot, ang, dx, dy):
            c, s = math.cos(ang), math.sin(ang)
            out = []
            for q in parts:
                x, y = q.x - pivot[0], q.y - pivot[1]
                out.append(Part(q.kind, pivot[0] + c * x - s * y + dx, pivot[1] + s * x + c * y + dy, q.yaw + ang,
                                q.sx, q.sy, q.z0, q.z1, q.mat, q.collide))
            return out

        def try_move(it, i0, i1, propose, label):
            mine = set(range(i0, i1))
            others = [g for jt in self.items for j, q in enumerate(jt.parts)
                      if not (jt is it and j in mine) and q.collide and q.z0 < 0.25 for g in [q.footprint()]]
            others.append(self.band)
            tree = STRtree(others)
            for _ in range(25):
                pivot, ang, dx, dy = propose()
                new = moved(it.parts[i0:i1], pivot, ang, dx, dy)
                fps = low(new)
                if not fps or not all(self.floor_buf.contains(g) for g in fps):
                    continue
                if any(others[j].intersection(g).area > 1e-4 for g in fps for j in tree.query(g)):
                    continue
                it.parts[i0:i1] = new
                moves.append(f'{it.name or it.kind}: {label} ({math.degrees(ang):+.0f} deg, {math.hypot(dx, dy):.2f} m)')
                return True
            return False
        for it in self.items:
            if it.kind == 'door_leaf' and it.hinge is not None and rng.random() < 0.35:
                h, udir, n = it.hinge
                sgn = 1.0 if n[0] * udir[1] - n[1] * udir[0] > 0 else -1.0
                th = math.radians(float(rng.uniform(30, 60)))
                try_move(it, 0, len(it.parts), lambda: (h, sgn * th, 0.0, 0.0), 'half shut')
            elif it.chunks:
                for i0, i1, pivot, out_dir in it.chunks:
                    if rng.random() < 0.7:
                        def prop(pivot=pivot, out_dir=out_dir):
                            d = float(rng.uniform(0.05, 0.35)) if it.kind == 'dining' else float(rng.uniform(0.1, 0.5))
                            side = float(rng.uniform(-0.08, 0.08))
                            dx, dy = out_dir * d + np.array([-out_dir[1], out_dir[0]]) * side
                            ang = math.radians(float(rng.uniform(-15, 15) if it.kind == 'dining' else rng.uniform(-90, 90)))
                            return pivot, ang, float(dx), float(dy)
                        try_move(it, i0, i1, prop, 'chair moved')
            elif it.kind in self.MOVABLE and rng.random() < 0.8:
                c = it.fp.centroid

                def prop(c=c):
                    r, a = float(rng.uniform(0.1, 0.45)), float(rng.uniform(0, 2 * math.pi))
                    return (c.x, c.y), math.radians(float(rng.uniform(-35, 35))), r * math.cos(a), r * math.sin(a)
                try_move(it, 0, len(it.parts), prop, 'moved')
        self.day2_moves = moves
        occ2 = self.lidar_occ()
        self.day2_new = occ2 & (self.map_img == 254)       # what the LiDAR sees now on cells the map calls free
        self.day2_gone = ~occ2 & (self.map_img == 0) & self.map_free_c_near
        self.bump_only = self.lidar_occ(lambda p: p.blocks and not p.lidar, walls=False)
        return moves

    def write_day2(self, out_dir, name):
        with open(os.path.join(out_dir, f'{name}_day2.world'), 'w') as f:
            f.write(self.sdf(name + '_day2', note='Day-2 variant: the same flat a day later, run against the day-1 map '
                                                  f'{name}.yaml (chairs, small things and some doors moved).'))
        with open(os.path.join(out_dir, f'{name}_day2.json'), 'w') as f:
            json.dump(dict(name=name + '_day2', map=f'{name}.yaml', moves=self.day2_moves,
                           new_obstacle_cells=int(self.day2_new.sum()), gone_cells=int(self.day2_gone.sum())), f,
                      indent=1)

    # ------------------------------------------------------------------------------------------- output
    def build(self, tidy=False):
        self.fittings()
        self.leaves()
        self.furnish()
        if tidy:
            self.items = [i for i in self.items if i.kind not in LOOSE]
            self.notes.append('tidy: nothing loose on the floor')
        self.raster()

    def raster(self):
        minx, miny, maxx, maxy = self.floor.bounds
        m = WALL_T + 0.2
        self.ox = math.floor((minx - m) / MAP_RES) * MAP_RES
        self.oy = math.floor((miny - m) / MAP_RES) * MAP_RES
        nx = int(math.ceil((maxx + m - self.ox) / MAP_RES))
        ny = int(math.ceil((maxy + m - self.oy) / MAP_RES))
        k = int(round(MAP_RES / FINE))
        fx, fy = nx * k, ny * k
        xs = self.ox + (np.arange(fx) + 0.5) * FINE
        ys = self.oy + (np.arange(fy) + 0.5) * FINE
        X, Y = np.meshgrid(xs, ys)
        shapely.prepare(self.band)
        wall = shapely.contains_xy(self.band, X, Y)
        self._grid = (X, Y, fx, fy, nx, ny, k, wall)
        flo = shapely.contains_xy(self.floor, X, Y)
        self.wall_rects = merge_rects(wall, self.ox, self.oy, FINE)
        lid = wall.copy()
        blk = wall.copy()
        bump_only = np.zeros_like(wall)
        for it in self.items:
            for p in it.parts:
                if not (p.lidar or p.blocks):
                    continue
                g = p.footprint()
                b = g.bounds
                i0 = max(0, int((b[0] - self.ox) / FINE) - 1)
                i1 = min(fx, int((b[2] - self.ox) / FINE) + 2)
                j0 = max(0, int((b[1] - self.oy) / FINE) - 1)
                j1 = min(fy, int((b[3] - self.oy) / FINE) + 2)
                if i1 <= i0 or j1 <= j0:
                    continue
                msk = shapely.contains_xy(g, X[j0:j1, i0:i1], Y[j0:j1, i0:i1])
                if not msk.any():       # thinner than a cell: mark the cell under its centre
                    cx = min(max(int((g.centroid.x - self.ox) / FINE), 0), fx - 1)
                    cy = min(max(int((g.centroid.y - self.oy) / FINE), 0), fy - 1)
                    msk = np.zeros_like(msk)
                    msk[cy - j0, cx - i0] = True
                if p.lidar:
                    lid[j0:j1, i0:i1] |= msk
                if p.blocks:
                    blk[j0:j1, i0:i1] |= msk
                    if not p.lidar:
                        bump_only[j0:j1, i0:i1] |= msk

        def any_(a):
            return a.reshape(ny, k, nx, k).any(axis=(1, 3))

        def mean_(a):
            return a.reshape(ny, k, nx, k).mean(axis=(1, 3))
        occ = any_(lid)
        floor_c = mean_(flo) > 0.5
        free = floor_c & ~occ
        near = ndimage.binary_dilation(free, structure=np.ones((3, 3), bool))
        img = np.full((ny, nx), 205, np.uint8)
        img[free] = 254
        img[occ & near] = 0
        self.map_img = img
        self.map_free_c_near = near
        self.map_free = free
        # what the robot can physically reach and clean, vs what the map promises
        block_c = any_(blk)
        robo_free = floor_c & ~block_c
        r_cells = ROBOT_R / MAP_RES
        disk = disk_struct(r_cells)
        centres = robo_free & ~ndimage.binary_dilation(~robo_free, structure=disk)
        sx = int((self.spawn[0] - self.ox) / MAP_RES)
        sy = int((self.spawn[1] - self.oy) / MAP_RES)
        lab, _ = ndimage.label(centres)
        if lab[sy, sx] == 0:
            self.notes.append('spawn cell is not a free robot centre')
            reach_c = centres
        else:
            reach_c = lab == lab[sy, sx]
        clean = ndimage.binary_dilation(reach_c, structure=disk_struct(0.20 / MAP_RES)) & robo_free
        # the meter's denominator exactly as coverage_meter_node computes it from the map: 4-connected flood fill
        # from the start, robot radius 3 cells, cleaning radius 4, edge margin 3 (each a 4-neighbour dilation)
        four = ndimage.generate_binary_structure(2, 1)

        def dil4(m, r):
            return ndimage.binary_dilation(m, structure=four, iterations=r) if r else m
        lab2, _ = ndimage.label(free, structure=four)
        mreach = lab2 == lab2[sy, sx] if lab2[sy, sx] else free
        mdriv = mreach & ~dil4(~free, 3)
        mclean = dil4(mdriv, 4) & mreach & ~dil4(~free, 3)
        cell = MAP_RES ** 2
        self.stats = dict(
            floor_m2=round(self.floor.area, 2), rooms=len(self.rooms),
            map_free_m2=round(free.sum() * cell, 2), meter_cleanable_m2=round(mclean.sum() * cell, 2),
            robot_cleanable_m2=round(clean.sum() * cell, 2),
            map_cleanable_but_blocked_m2=round((mclean & ~clean).sum() * cell, 2),
            robot_share_of_meter=round(float((mclean & clean).sum() / max(mclean.sum(), 1)), 3),
            bump_only_m2=round(any_(bump_only).sum() * cell, 2),
            wall_boxes=len(self.wall_rects), parts=sum(len(i.parts) for i in self.items),
            items=sum(1 for i in self.items if not i.fixed), fittings=len(self.fitting_items),
            clutter=self.clutter, axis_aligned=round(axis_share(self.floor), 3), rotation_deg=round(math.degrees(
                self.angle), 2))
        self.robot_clean = clean
        self.bump_only = any_(bump_only)

    def write(self, out_dir, name):
        os.makedirs(out_dir, exist_ok=True)
        img = np.flipud(self.map_img)
        with open(os.path.join(out_dir, f'{name}.pgm'), 'wb') as f:
            f.write(f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode())
            f.write(img.tobytes())
        with open(os.path.join(out_dir, f'{name}.yaml'), 'w') as f:
            f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {MAP_RES}\n'
                    f'origin: [{self.ox:.3f}, {self.oy:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\n'
                    f'free_thresh: 0.196\n')
        x, y, yaw = self.spawn
        with open(os.path.join(out_dir, 'spawn.args'), 'w') as f:
            f.write(f'x_pose:={x:.3f} y_pose:={y:.3f} yaw:={yaw:.4f}\n')
        with open(os.path.join(out_dir, f'{name}.world'), 'w') as f:
            f.write(self.sdf(name))
        meta = dict(
            name=name, source=SOURCE, apartment_id=self.id, seed=self.seed,
            spawn=dict(x=round(x, 3), y=round(y, 3), yaw=round(yaw, 4)), stats=self.stats, notes=self.notes,
            rooms=[dict(id=r.rid, type=r.sub, role=r.role, m2=round(r.area, 2)) for r in self.rooms],
            items=[dict(name=i.name, kind=i.kind, variant=i.variant, room=i.room, fixed=i.fixed,
                        pushable_kg=PUSHABLE.get(i.kind),
                        x=round(i.fp.centroid.x, 3), y=round(i.fp.centroid.y, 3)) for i in self.items])
        with open(os.path.join(out_dir, f'{name}.json'), 'w') as f:
            json.dump(meta, f, indent=1)
        return meta

    def sdf(self, name, note=''):
        x, y, yaw = self.spawn
        out = ['<?xml version="1.0" ?>',
               f'<!-- {name}: furnished apartment for the coverage regression, generated by',
               '     oomwoo-health-kit bench/worldgen/sd2gz.py.',
               f'     Floor plan: {SOURCE},',
               f'     apartment {self.id}. Changes: rotated to the main wall axis, inner doors open',
               '     (leaf at 90 degrees), entrance and balcony doors closed, walls rebuilt as boxes from the floor',
               f'     outline, furniture added by rules (seed {self.seed}). Spawn: x_pose:={x:.3f} y_pose:={y:.3f}',
               f'     yaw:={yaw:.4f}. Primitives only: gpu_lidar under llvmpipe misses meshes.' + (f'\n     {note}' if note else '')
               + ' -->',
               '<sdf version="1.8">', '  <world name="default">',
               '    <physics type="ode">', '      <real_time_update_rate>200</real_time_update_rate>',
               '      <max_step_size>0.005</max_step_size>', '      <real_time_factor>1</real_time_factor>',
               '    </physics>',
               '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
               '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
               '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
               '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">',
               '      <render_engine>ogre2</render_engine>', '    </plugin>',
               '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>',
               '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
               '    <light type="directional" name="sun">', '      <cast_shadows>false</cast_shadows>',
               '      <pose>0 0 10 0 0 0</pose>', '      <diffuse>0.9 0.9 0.9 1</diffuse>',
               '      <direction>-0.5 0.1 -0.9</direction>', '    </light>']
        minx, miny, maxx, maxy = self.floor.bounds
        size = 2 * max(abs(minx), abs(miny), abs(maxx), abs(maxy)) + 4
        r, g, b = MAT['floor']
        out += ['    <model name="ground_plane">', '      <static>true</static>', '      <link name="link">',
                f'        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>{size:.0f} '
                f'{size:.0f}</size></plane></geometry></collision>',
                f'        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>{size:.0f} {size:.0f}'
                f'</size></plane></geometry><material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1'
                '</diffuse></material></visual>', '      </link>', '    </model>']
        walls = [Part('box', (x0 + x1) / 2, (y0 + y1) / 2, 0.0, x1 - x0, y1 - y0, 0.0, WALL_H, 'wall', True)
                 for x0, y0, x1, y1 in self.wall_rects]
        out += model_xml('walls', walls)
        names = {}
        for it in self.items:
            k = it.kind
            names[k] = names.get(k, 0) + 1
            it.name = f'{k}_{names[k]}'
            if it.kind == 'desk' and it.chunks:
                # the office chair rolls on casters: a free body the robot can push (10 kg, caster friction 0.03)
                i0, i1 = it.chunks[0][:2]
                out += model_xml(it.name, it.parts[:i0] + it.parts[i1:])
                out += model_xml(it.name + '_chair', it.parts[i0:i1], 10.0, mu=0.03)
            else:
                out += model_xml(it.name, it.parts, PUSHABLE.get(it.kind))
        out += ['  </world>', '</sdf>', '']
        return '\n'.join(out)


def model_xml(name, parts, mass=None, mu=PUSH_MU):
    out = [f'    <model name="{name}">', f'      <static>{"false" if mass else "true"}</static>', '      <link name="link">']
    fric = ''
    if mass:
        cps = [p for p in parts if p.collide and p.z1 > p.z0]
        b = unary_union([p.footprint() for p in cps]).bounds
        z0, z1 = min(p.z0 for p in cps), max(p.z1 for p in cps)
        cx, cy, cz = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2, (z0 + z1) / 2
        dx, dy, dz = b[2] - b[0], b[3] - b[1], z1 - z0
        ixx, iyy, izz = mass / 12 * (dy * dy + dz * dz), mass / 12 * (dx * dx + dz * dz), mass / 12 * (dx * dx + dy * dy)
        out.append(f'        <inertial><pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose><mass>{mass}</mass><inertia>'
                   f'<ixx>{ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{iyy:.6f}</iyy><iyz>0</iyz><izz>{izz:.6f}</izz>'
                   '</inertia></inertial>')
        fric = (f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>')
    for i, p in enumerate(parts):
        zc, h = (p.z0 + p.z1) / 2, p.z1 - p.z0
        if h <= 0:
            continue
        pose = f'<pose>{p.x:.4f} {p.y:.4f} {zc:.4f} 0 0 {p.yaw:.5f}</pose>'
        if p.kind == 'cyl':
            geo = f'<cylinder><radius>{p.sx / 2:.4f}</radius><length>{h:.4f}</length></cylinder>'
        else:
            geo = f'<box><size>{p.sx:.4f} {p.sy:.4f} {h:.4f}</size></box>'
        r, g, b = MAT[p.mat]
        mat = f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>'
        if p.collide:
            out.append(f'        <collision name="c{i}">{pose}<geometry>{geo}</geometry>{fric}</collision>')
        out.append(f'        <visual name="v{i}">{pose}<geometry>{geo}</geometry>{mat}</visual>')
    out += ['      </link>', '    </model>']
    return out


# ----------------------------------------------------------------------------------------------- helpers
def snap(g):
    """Coordinates on the 1 cm grid, without keeping the grid on the geometry (GEOS then buffers it to EMPTY)."""
    return shapely.set_precision(shapely.set_precision(g, FINE), 0)


def dominant_angle(polys):
    angs, ws = [], []
    for p in polys:
        for ring in [p.exterior] + list(p.interiors):
            c = np.asarray(ring.coords)
            d = np.diff(c, axis=0)
            angs.append(np.mod(np.arctan2(d[:, 1], d[:, 0]), np.pi / 2))
            ws.append(np.hypot(d[:, 0], d[:, 1]))
    a, w = np.concatenate(angs), np.concatenate(ws)
    hist, edges = np.histogram(a, bins=90, range=(0, np.pi / 2), weights=w)
    k = int(np.argmax(hist + np.roll(hist, 1) + np.roll(hist, -1)))
    peak = (edges[k] + edges[k + 1]) / 2
    diff = np.mod(a - peak + np.pi / 4, np.pi / 2) - np.pi / 4
    m = np.abs(diff) < np.radians(2)
    return float(peak + np.average(diff[m], weights=w[m]))


def axis_share(poly):
    tot = ok = 0.0
    for ring in [poly.exterior] + list(poly.interiors):
        c = np.asarray(ring.coords)
        d = np.diff(c, axis=0)
        L = np.hypot(d[:, 0], d[:, 1])
        a = np.degrees(np.mod(np.arctan2(d[:, 1], d[:, 0]), np.pi / 2))
        good = (a < 1) | (a > 89)
        tot += L.sum()
        ok += L[good].sum()
    return ok / max(tot, 1e-9)


def disk_struct(r):
    n = int(math.ceil(r))
    yy, xx = np.mgrid[-n:n + 1, -n:n + 1]
    return (xx ** 2 + yy ** 2) <= r * r


def merge_rects(M, ox, oy, res):
    """Boolean grid -> rectangles (x0, y0, x1, y1): equal row runs merged downward; the transposed pass is used
    when it gives fewer boxes."""
    def runs(row):
        d = np.diff(np.concatenate(([0], row.astype(np.int8), [0])))
        return list(zip(np.flatnonzero(d == 1).tolist(), np.flatnonzero(d == -1).tolist()))

    def sweep(A):
        rects, active = [], {}
        for y in range(A.shape[0] + 1):
            rs = set(runs(A[y])) if y < A.shape[0] else set()
            for key in [k for k in active if k not in rs]:
                rects.append((key[0], active.pop(key), key[1], y))
            for r in rs:
                if r not in active:
                    active[r] = y
        return rects
    a = sweep(M)
    b = [(y0, x0, y1, x1) for x0, y0, x1, y1 in sweep(M.T)]
    best = a if len(a) <= len(b) else b
    return [(ox + x0 * res, oy + y0 * res, ox + x1 * res, oy + y1 * res) for x0, y0, x1, y1 in best]


def load(df, apt_id):
    g = df[df.apartment_id == apt_id]
    fz = g[g.entity_type == 'area'].elevation.min()
    rows = []
    for r in g.itertuples():
        geom = wkt.loads(r.geometry)
        if geom.geom_type == 'MultiPolygon':
            geom = max(geom.geoms, key=lambda x: x.area)
        if geom.geom_type != 'Polygon' or geom.area <= 0:
            continue
        rows.append(dict(type=r.entity_type, sub=r.entity_subtype, geom=geom.buffer(0), rel_z=r.elevation - fz,
                         h=r.height))
    return rows


# ----------------------------------------------------------------------------------------------- preview
def render(apt, path, title, day2=False):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrow
    from matplotlib.lines import Line2D
    fig, axs = plt.subplots(1, 2, figsize=(16, 8.2))
    ax = axs[0]

    def fill(ax, g, **kw):
        for p in getattr(g, 'geoms', [g]):
            if p.is_empty or p.geom_type != 'Polygon':
                continue
            x, y = p.exterior.xy
            ax.fill(x, y, **kw)
    fill(ax, apt.floor, fc='#f4ede2', ec='none', zorder=0)
    for x0, y0, x1, y1 in apt.wall_rects:
        ax.fill([x0, x1, x1, x0], [y0, y0, y1, y1], fc='#3d3d3d', ec='none', zorder=1)
    for w in apt.windows:
        g = w.intersection(apt.band)
        fill(ax, g, fc='#a9d3e8', ec='none', zorder=2)
    for d in apt.doors:
        if d.kind in ('entrance', 'balcony', 'closed'):
            fill(ax, d.poly.intersection(apt.band), fc='#9b7b5a' if d.kind == 'entrance' else '#c9b79e', ec='none',
                 zorder=2)
        if getattr(d, 'leaf_arc', None) is not None:
            h, udir, n, L, th = d.leaf_arc
            t = np.linspace(0, th, 30)
            pts = h + L * (np.cos(t)[:, None] * udir + np.sin(t)[:, None] * n)
            ax.plot(pts[:, 0], pts[:, 1], color='#999', lw=0.6, ls=':', zorder=3)
    parts = [(p, it) for it in apt.items for p in it.parts]
    parts.sort(key=lambda pi: pi[0].z1)
    for p, it in parts:
        r, g, b = MAT[p.mat]
        fill(ax, p.footprint(), fc=(r, g, b), ec='#3a3a3a', lw=0.35, zorder=4)
    for room in apt.rooms:
        c = room.poly.representative_point()
        ax.text(c.x, c.y, f'{room.role}\n{room.area:.1f} m²', fontsize=7, ha='center', va='center', color='#555',
                zorder=6, bbox=dict(fc='white', ec='none', alpha=0.6, pad=0.5))
    x, y, yaw = apt.spawn
    ax.add_patch(FancyArrow(x, y, 0.35 * math.cos(yaw), 0.35 * math.sin(yaw), width=0.06, color='#d22', zorder=7))
    ax.set_aspect('equal')
    ax.set_title(title, fontsize=10)
    ax.axis('off')
    # what the robot meets
    ax = axs[1]
    img = apt.map_img
    rgb = np.zeros(img.shape + (3,))
    rgb[img == 254] = (1, 1, 1)
    rgb[img == 205] = (0.82, 0.82, 0.82)
    rgb[img == 0] = (0.08, 0.08, 0.08)
    only = apt.bump_only
    rgb[only & (img == 254)] = (0.98, 0.55, 0.1)
    blocked = apt.map_free & ~apt.robot_clean & ~only
    rgb[blocked] = (0.65, 0.78, 0.95)
    if day2:
        rgb[apt.day2_new] = (0.85, 0.1, 0.45)
    ext = (apt.ox, apt.ox + img.shape[1] * MAP_RES, apt.oy, apt.oy + img.shape[0] * MAP_RES)
    ax.imshow(rgb, origin='lower', extent=ext, interpolation='nearest')
    # outlines of what the robot drives under
    for it in apt.items:
        if it.kind in ('bed', 'sofa', 'coffee_table', 'dining', 'desk', 'tv_unit', 'nightstand', 'dresser',
                       'sideboard', 'shoe_cabinet', 'sink', 'toilet', 'kitchen', 'built_in', 'armchair'):
            if any(p.z0 >= ROBOT_TOP for p in it.parts if p.collide or p.z0 < 0.8):
                fill(ax, it.fp, fc='none', ec='#2a8a3a', lw=0.6, ls='--', zorder=3)
    ax.add_patch(FancyArrow(x, y, 0.35 * math.cos(yaw), 0.35 * math.sin(yaw), width=0.06, color='#d22', zorder=7))
    s = apt.stats
    ax.set_title(f"robot's view: map at 8.8 cm  |  coverage_meter counts {s['meter_cleanable_m2']} m², the robot can "
                 f"reach {100 * s['robot_share_of_meter']:.1f} % of it", fontsize=10)
    extra = [Line2D([], [], color='#d91a73', lw=6, label='seen now, free on the day-1 map')] if day2 else []
    ax.legend(handles=extra + [Line2D([], [], color='#141414', lw=6, label='LiDAR sees it (map: occupied)'),
                       Line2D([], [], color='#fa8c1a', lw=6, label='bumper only: under the LiDAR plane'),
                       Line2D([], [], color='#a6c7f2', lw=6, label='free on the map, out of the robot\'s reach'),
                       Line2D([], [], color='#2a8a3a', lw=1, ls='--', label='furniture it can drive under'),
                       Line2D([], [], color='#d22', lw=3, label='start, in front of the dock')],
              loc='lower center', bbox_to_anchor=(0.5, -0.12), ncol=3, fontsize=7, frameon=False)
    ax.set_aspect('equal')
    ax.axis('off')
    fig.tight_layout()
    fig.savefig(path, dpi=110, bbox_inches='tight')
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('candidates')
    ap.add_argument('out')
    ap.add_argument('apartments', nargs='+', help='APARTMENT_ID or APARTMENT_ID=NAME')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--stats', help='no worlds: write one CSV line of stats per apartment to this file')
    ap.add_argument('--day2', action='store_true', help='also write <name>_day2.world: the flat a day later')
    ap.add_argument('--tidy', action='store_true',
                    help='also write <name>_tidy.world/.yaml: the same flat with nothing loose on the floor')
    args = ap.parse_args()
    if args.stats:
        df = pd.read_parquet(args.candidates)
        ids = list(df.apartment_id.unique()) if args.apartments == ['all'] else args.apartments
        rows = []
        for apt_id in ids:
            try:
                apt = Apartment(load(df, apt_id), apt_id, args.seed)
                apt.build()
                rows.append(dict(apartment_id=apt_id, ok=True, notes=' | '.join(apt.notes), **apt.stats))
            except Exception as e:      # noqa: BLE001  a plan the rules cannot handle is skipped, not fatal
                rows.append(dict(apartment_id=apt_id, ok=False, notes=f'{type(e).__name__}: {e}'))
        pd.DataFrame(rows).to_csv(args.stats, index=False)
        print(len(rows), 'apartments ->', args.stats)
        return
    df = pd.read_parquet(args.candidates)
    for spec in args.apartments:
        apt_id, _, name = spec.partition('=')
        ids = [i for i in df.apartment_id.unique() if i.startswith(apt_id)]
        if len(ids) != 1:
            raise SystemExit(f'{apt_id}: {len(ids)} apartments match')
        apt_id = ids[0]
        name = name or f'sd_{apt_id[:8]}'
        apt = Apartment(load(df, apt_id), apt_id, args.seed)
        apt.build()
        d = os.path.join(args.out, name)
        meta = apt.write(d, name)
        render(apt, os.path.join(d, f'{name}_plan.png'), f'{name}  ({apt.floor.area:.0f} m², {len(apt.rooms)} rooms, '
                                                          f'seed {args.seed})')
        if args.tidy:
            tidy = Apartment(load(df, apt_id), apt_id, args.seed)
            tidy.build(tidy=True)
            tidy.write(d, name + '_tidy')
            render(tidy, os.path.join(d, f'{name}_tidy_plan.png'), f'{name}, tidy ({tidy.floor.area:.0f} m²)')
            assert open(os.path.join(d, 'spawn.args')).read() == f'x_pose:={apt.spawn[0]:.3f} y_pose:={apt.spawn[1]:.3f} ' \
                f'yaw:={apt.spawn[2]:.4f}\n'
        if args.day2:
            moves = apt.day2(int(hashlib.sha256(f'{apt_id}:day2'.encode()).hexdigest()[:8], 16))
            apt.write_day2(d, name)
            render(apt, os.path.join(d, f'{name}_day2_plan.png'), f'{name}, a day later ({len(moves)} changes)',
                   day2=True)
        print(name, json.dumps(meta['stats']), '; '.join(apt.notes))


if __name__ == '__main__':
    main()
