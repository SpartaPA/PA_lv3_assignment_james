"""Generate a seeded round with random floor positions, headings and resting poses."""
import argparse
import json
import math
from pathlib import Path
import random
import secrets

from pxr import Gf, Usd, UsdGeom
from build_usd import FLOOR_SPOTS

ROOT = Path(__file__).resolve().parents[1]
# Half width (or maximum radius), height, circular cross-section.
SHAPES = {'can_slim': (.0265, .134, True), 'pet_bottle': (.0325, .210, True),
          'paper_pack': (.0275, .095, False)}
HALF_ZONE = .1025
EDGE_MARGIN = .003


def place(rng, item, space):
    radius, height, round_body = SHAPES[item]
    lying = rng.choice([False, True])
    # Sample around the footprint centre. The USD origin is the centre of the bottom face.
    while True:
        yaw = rng.uniform(-180., 180.)
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        if lying:
            hx = abs(c)*height/2 + abs(s)*radius
            hy = abs(s)*height/2 + abs(c)*radius
        else:
            hx = hy = radius if round_body else radius*(abs(c)+abs(s))
        rx, ry = HALF_ZONE-EDGE_MARGIN-hx, HALF_ZONE-EDGE_MARGIN-hy
        if min(rx, ry) >= 0:
            break
    sx, sy = FLOOR_SPOTS[space]
    cx = sx/1000 + rng.uniform(-rx, rx)
    cy = sy/1000 + rng.uniform(-ry, ry)
    return dict(item=item, space=space, pose='lying' if lying else 'upright',
                x_m=cx-(height*c/2 if lying else 0), y_m=cy-(height*s/2 if lying else 0),
                z_m=radius if lying else 0., yaw_deg=yaw, pitch_deg=90. if lying else 0.)


def draw(seed):
    rng = random.Random(seed)
    spaces = list(FLOOR_SPOTS)
    rng.shuffle(spaces)
    return [place(rng, item, space) for item, space in zip(SHAPES, spaces)]


def write(seed):
    items = draw(seed)
    directory = ROOT/'usd/rounds'
    directory.mkdir(exist_ok=True)
    stem = directory/f'round_{seed:03d}'
    stage = Usd.Stage.CreateNew(str(stem.with_suffix('.usda')))
    stage.GetRootLayer().subLayerPaths.append('../project3_world.usda')
    for i, item in enumerate(items, 1):
        prim = stage.OverridePrim(f'/World/Project3/Items/Item{i}')
        pose = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,1,0),item['pitch_deg']))
        pose *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),item['yaw_deg']))
        pose.SetTranslateOnly(Gf.Vec3d(*(item[k] for k in ('x_m','y_m','z_m'))))
        UsdGeom.Xformable(prim).MakeMatrixXform().Set(pose)
    stage.GetRootLayer().Save()
    stem.with_suffix('.json').write_text(json.dumps({'seed':seed,'items':items},indent=2)+'\n')
    print(f'{stem.name}:', ', '.join(f"{i['item']}={i['pose']}" for i in items))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed',type=int,help='omit for a new random round')
    args=parser.parse_args()
    write(args.seed if args.seed is not None else secrets.randbits(32))
