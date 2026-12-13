"""Isaac Sim 6.x 분리수거 장면: upstream waffle 장면(로봇·방·센서) + 시나리오의 물체·수거함.

/isaac-sim/python.sh 로 실행한다 (sim/run.sh 가 컨테이너 안에서 호출).
upstream waffle-mpx-lyrical/sim/scene.py (9fbf0c1) 의 build() 를 따르고, 센서·명령 브리지는
sim/isaac_bridge/ros_io.py 의 RosIO 를 import 한다.

  /isaac-sim/python.sh sim/recycle_scene.py robot.urdf --isaac-bridge sim/isaac_bridge \\
      --scenario sim/scenarios/basic.json --output /out [--headless]
"""
import argparse
import json
import math
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

parser = argparse.ArgumentParser()
parser.add_argument('urdf', type=Path)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--isaac-bridge', type=Path, default=Path(__file__).resolve().parent / 'isaac_bridge',
                    help='Isaac 센서·명령 브리지 폴더 (ros_io.py 위치)')
parser.add_argument('--scenario', type=Path, required=True)
parser.add_argument('--objects', type=Path, default=Path(__file__).with_name('objects.json'))
parser.add_argument('--headless', action='store_true')
parser.add_argument('--steps', type=int, default=0, help='이 프레임 수 후 종료 (0 = 계속)')
parser.add_argument('--keep-base-friction', action='store_true', help='upstream 과 같은 차체 마찰 (비교용)')
parser.add_argument('--assets', type=Path, default=None, help='project3_isaac_assets 폴더 (시나리오 world=project3)')
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': args.headless})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
enable_extension('isaacsim.ros2.bridge')  # Isaac 내부 ROS 2 (rclpy) 라이브러리를 쓸 수 있게
app.update()

import omni.replicator.core as rep  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402
from isaacsim.core.experimental.prims import Articulation  # noqa: E402

sys.path.insert(0, str(args.isaac_bridge.resolve()))
from ros_io import RosIO  # noqa: E402  (sim/isaac_bridge)

SCENARIO = json.loads(args.scenario.read_text())
SHAPES = json.loads(args.objects.read_text())
PROJECT3 = SCENARIO.get('world') == 'project3'
ACT_DATA = SCENARIO.get('world') == 'act_data'  # ACT 학습 데이터 장면 (sim/act_data/, 2026-12-04)
ASSETS = Path(__file__).resolve().parent / 'assets'
# 학습 데이터 장면의 물체 풀: 실물과 같은 제품 에셋. 쓰지 않는 것은 멀리 치워 둔다 (/sim/act_data/reset 으로 배치)
ACT_POOL = (['cola_can'] + [f'coke_{i}' for i in range(6)] + ['pokemon_bottle', 'chocoemon', 'matchaemon'])
ACT_POOL_FILE = {'cola_can': 'cola_can/can.usda', 'pokemon_bottle': 'pokemon_bottle/bottle.usda',
                 'chocoemon': 'chocoemon/carton.usda', 'matchaemon': 'matchaemon/carton.usda',
                 **{f'coke_{i}': f'coke/coke_{i}.usda' for i in range(6)}}
if PROJECT3:  # 발제 경기장: 좌표·물품은 에셋 기준 (sim/p3_assets.py)
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import p3_assets  # noqa: E402
    ARENA = p3_assets.arena(args.assets)
    ITEMS = p3_assets.round_items(SCENARIO['round'], args.assets) if SCENARIO.get('round') else []
    SCENARIO.setdefault('robot_start', list(ARENA['robot_start']))
    if isinstance(SCENARIO['robot_start'], str) and SCENARIO['robot_start'].startswith('grasp:'):
        # 팔 단독 시험: 그 바닥 물품을 집는 자세에서 시작 (물품 중심 = grasp_cell, 누운 물품 축 = 팔 방향)
        item = next(i for i in ITEMS if i['name'] == SCENARIO['robot_start'].split(':', 1)[1])
        SCENARIO['robot_start'] = list(p3_assets.floor_grasp_pose(item, ARENA['walls']))
    SCENARIO.setdefault('objects', [{'name': i['name'], 'class': i['class']} for i in ITEMS])
    SCENARIO.setdefault('bins', [])


# ---------------------------------------------------------------- upstream scene.py 와 같은 함수
def fixed_link(frame):
    """frame 에서 fixed 관절만 따라 올라가 닿는 링크와 그 링크 기준 변환. 손목 D435 는 link5 에서 멈춘다."""
    joints = {j.find('child').get('link'): j for j in ET.parse(args.urdf).findall('joint')}
    matrix = Gf.Matrix4d(1)
    while frame in joints and joints[frame].get('type') == 'fixed':
        joint = joints[frame]
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        r, p, y = [math.degrees(float(v)) for v in origin.get('rpy', '0 0 0').split()]
        transform = Gf.Matrix4d(1)
        rotation = (Gf.Rotation(Gf.Vec3d.XAxis(), r) * Gf.Rotation(Gf.Vec3d.YAxis(), p)
                    * Gf.Rotation(Gf.Vec3d.ZAxis(), y))
        transform.SetRotate(rotation)
        transform.SetTranslateOnly(Gf.Vec3d(*xyz))
        matrix *= transform
        frame = joint.find('parent').get('link')
    return frame, matrix


def fixed_transform(frame):
    """base_footprint 기준 변환 (그 사이가 모두 fixed 관절이어야 함)."""
    link, matrix = fixed_link(frame)
    assert link == 'base_footprint', f'{frame} 는 {link} 에 움직이는 관절로 붙어 있음'
    return matrix


def contact_material(stage, name, friction, combine):
    material = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/' + name)
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(friction)
    physics.CreateDynamicFrictionAttr(friction)
    physics.CreateRestitutionAttr(0.)
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr(combine)
    return material


def bind_contacts(stage, prims, base):
    tire = contact_material(stage, 'tire', 1., 'max')
    caster = contact_material(stage, 'caster', 0., 'min')
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
    for prim in prims:
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        parent = prim.GetParent()
        if parent.GetName().startswith('wheel_'):
            material = tire
        elif str(parent.GetPath()) == base and bounds.ComputeWorldBound(prim).ComputeAlignedRange().GetMin()[2] < .01:
            material = caster
        else:
            continue
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, 'physics')


def camera_reader(stage, base, stream):
    frame = f'camera_{stream}_optical_frame'
    # 카메라가 붙은 링크(손목 D435 면 link5) 아래에 두어 팔과 함께 움직이게 한다. merge_fixed_joints 로
    # wrist_bracket 등은 link5 에 합쳐지므로 그 링크 prim 의 좌표계가 URDF 링크 좌표계와 같다.
    link, transform = fixed_link(frame)
    parent = base if link == 'base_footprint' else next(
        str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(base)) if p.GetName() == link)
    cam = UsdGeom.Camera.Define(stage, parent + '/sensor_' + stream)
    flip = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(), 180))
    cam.AddTransformOp().Set(flip * transform)
    cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.0))
    cam.CreateHorizontalApertureAttr(20.0)
    cam.CreateVerticalApertureAttr(15.0)
    # color_fx: 실물 D435 컬러 카메라 fx (640x480 px). 학습 데이터 장면은 실물과 같은 화각이어야 한다 (실물 606.4)
    color_focal = SCENARIO.get('color_fx', 457.6) * 20.0 / 640
    cam.CreateFocalLengthAttr(color_focal if stream == 'color' else 10.5)
    product = rep.create.render_product(str(cam.GetPath()), (640, 480))
    annotator = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane' if stream == 'depth' else 'rgb')
    annotator.attach(product)
    return product, annotator, float(cam.GetFocalLengthAttr().Get()) * 640 / 20


# ---------------------------------------------------------------- 시나리오 물체·수거함
def static_box(stage, path, center, size, color=None):
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1)
    box.AddTranslateOp().Set(Gf.Vec3d(*center))
    box.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    if color:
        box.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    return box


def object_yaw(obj):
    if obj.get('yaw', 'auto') != 'auto':
        return float(obj['yaw'])
    sx, sy, _ = SCENARIO['robot_start']
    x, y = obj['xy']
    return math.atan2(y - sy, x - sx) + math.radians(SCENARIO.get('arm_yaw_deg', 84.7))


def add_object(stage, obj, material):
    """누운 물체: 긴 축이 yaw 방향. 동역학 강체."""
    spec = SHAPES[obj['class']]
    path = '/World/Objects/' + obj['name']
    xf = UsdGeom.Xform.Define(stage, path)
    if spec['shape'] == 'cylinder':
        geom = UsdGeom.Cylinder.Define(stage, path + '/geom')
        geom.CreateRadiusAttr(spec['radius'])
        geom.CreateHeightAttr(spec['length'])
        geom.CreateAxisAttr('X')
        geom.CreateExtentAttr([Gf.Vec3f(-spec['length'] / 2, -spec['radius'], -spec['radius']),
                               Gf.Vec3f(spec['length'] / 2, spec['radius'], spec['radius'])])
        z = spec['radius']
    else:
        geom = UsdGeom.Cube.Define(stage, path + '/geom')
        geom.CreateSizeAttr(1)
        geom.AddScaleOp().Set(Gf.Vec3f(*spec['size']))
        z = spec['size'][2] / 2
    geom.CreateDisplayColorAttr([Gf.Vec3f(*spec['color'])])
    UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(material, UsdShade.Tokens.weakerThanDescendants, 'physics')
    xf.AddTranslateOp().Set(Gf.Vec3d(obj['xy'][0], obj['xy'][1], z + 0.002))
    xf.AddRotateZOp().Set(math.degrees(object_yaw(obj)))
    UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
    UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr(spec['mass'])
    # 20 g 안팎의 가벼운 물체를 손가락이 조이면 접촉 침투를 밀어내는 속도가 커져 물체가 튕겨 나간다.
    # 밀어내는 속도를 제한하고 솔버 반복을 늘린다 (시뮬레이션 안정화, 실물과 무관).
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(xf.GetPrim())
    rb.CreateMaxDepenetrationVelocityAttr(SHAPES.get('physics', {}).get('max_depenetration_velocity', 0.3))
    rb.CreateSolverPositionIterationCountAttr(SHAPES.get('physics', {}).get('solver_position_iterations', 32))
    rb.CreateSolverVelocityIterationCountAttr(4)


def add_bin(stage, b):
    spec = SHAPES['bin']
    (ix, iy), h, t = spec['inner'], spec['height'], spec['wall']
    x, y = b['xy']
    base = f"/World/Bins/{b['class']}_bin"
    static_box(stage, base + '/floor', (x, y, t / 2), (ix + 2 * t, iy + 2 * t, t), spec['color'])
    for name, dx, dy, sx, sy in (('n', 0, (iy + t) / 2, ix + 2 * t, t), ('s', 0, -(iy + t) / 2, ix + 2 * t, t),
                                 ('e', (ix + t) / 2, 0, t, iy), ('w', -(ix + t) / 2, 0, t, iy)):
        static_box(stage, f'{base}/{name}', (x + dx, y + dy, h / 2), (sx, sy, h), spec['color'])


def add_project3(stage):
    """발제 레이아웃(맵·수거함) 참조 + 회차 물품 배치 + 장애물 변형. 에셋 파일은 고치지 않는다."""
    assets = (args.assets or p3_assets.root()).resolve()
    arena = stage.DefinePrim('/World/Project3', 'Xform')
    arena.GetReferences().AddReference(str(assets / 'usd' / 'project3_layout.usda'))
    stage.GetPrimAtPath('/World/Project3/Obstacles').GetVariantSets().GetVariantSet('obstacle') \
        .SetVariantSelection(SCENARIO.get('obstacle', 'none'))
    physics = SHAPES.get('physics', {})
    for item in ITEMS:  # draw_round.py 와 같은 방식: 참조 교체 + 위치·회전
        prim = stage.OverridePrim(f'/World/Project3/Items/{item["name"]}')
        prim.GetReferences().ClearReferences()
        prim.GetReferences().AddReference(str(assets / 'usd' / 'props' / f'{item["asset"]}.usda'))
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        # 바닥 배치 (12-03): 회차 JSON 의 밑면 중심 (x, y, z) 과 pitch(y 축) → yaw(z 축). 0.5 mm 띄워 바닥과 겹치지 않게
        xf.AddTranslateOp().Set(Gf.Vec3d(item['xy'][0], item['xy'][1], item['z'] + 0.0005))
        xf.AddRotateZOp().Set(math.degrees(item['yaw']))
        if item['pitch']:
            xf.AddRotateYOp().Set(math.degrees(item['pitch']))
        # 가벼운 물체 파지 안정화 (objects.json physics, 실물과 무관)
        rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        rb.CreateMaxDepenetrationVelocityAttr(physics.get('max_depenetration_velocity', 1.0))
        rb.CreateSolverPositionIterationCountAttr(physics.get('solver_position_iterations', 32))
        # 물품 접촉 마찰 (에셋 파일은 그대로, 이 장면에서만 덮어씀)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            contact_material(stage, 'item', physics.get('grip_friction', 1.0), 'max'),
            UsdShade.Tokens.strongerThanDescendants, 'physics')
    print(f'[recycle_scene] 발제 경기장: 물품 {len(ITEMS)}, 장애물 {SCENARIO.get("obstacle", "none")}', flush=True)


# ---------------------------------------------------------------- ACT 학습 데이터 장면
class ActData:
    """바닥(질감 교체) + 물체 풀 + 조명. /sim/act_data/reset (std_msgs/String JSON) 으로 에피소드마다 다시 배치:
      {"poses": {이름: [x, y, z, qw, qx, qy, qz]}, "floor": 번호, "dome": 세기, "sun": [세기, 고도°, 방위°],
       "tint": [r, g, b], "seq": n}
    poses 에 없는 풀 물체는 멀리 치운다. 적용 후 물체가 가라앉도록 몇 프레임 지나 /sim/act_data/ready 에 seq 를 돌려준다.
    """

    def __init__(self, stage):
        self.stage = stage
        self.floors = sorted((ASSETS / 'floor').glob('floor_*.png'))
        static_box(stage, '/World/Floor', (0, 0, -.05), (8, 8, .1))  # 충돌용 (보이지 않게 질감 판을 위에 덮음)
        mesh = UsdGeom.Mesh.Define(stage, '/World/FloorLook')
        h, rep_m = 4.0, 0.6  # 4 m 반경, 질감 한 장 = 0.6 m
        mesh.CreatePointsAttr([(-h, -h, 0.0005), (h, -h, 0.0005), (h, h, 0.0005), (-h, h, 0.0005)])
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateNormalsAttr([(0, 0, 1)] * 4)
        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray,
                                                     UsdGeom.Tokens.vertex)
        n = 2 * h / rep_m
        st.Set([(0, 0), (n, 0), (n, n), (0, n)])
        self.mesh = mesh
        self.materials = []
        for i, f in enumerate(self.floors):
            mat = UsdShade.Material.Define(stage, f'/World/Looks/floor_{i}')
            sh = UsdShade.Shader.Define(stage, f'/World/Looks/floor_{i}/pbr')
            sh.CreateIdAttr('UsdPreviewSurface')
            sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.9)
            tex = UsdShade.Shader.Define(stage, f'/World/Looks/floor_{i}/tex')
            tex.CreateIdAttr('UsdUVTexture')
            tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(f))
            tex.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
            tex.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
            reader = UsdShade.Shader.Define(stage, f'/World/Looks/floor_{i}/st')
            reader.CreateIdAttr('UsdPrimvarReader_float2')
            reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
            tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
            sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
            self.materials.append(mat)
        self.set_floor(0)
        self.sun = UsdLux.DistantLight.Define(stage, '/World/Sun')
        self.sun.CreateIntensityAttr(0.0)
        self.sun.CreateAngleAttr(1.0)
        self.sun_xf = UsdGeom.Xformable(self.sun)
        self.sun_rot = self.sun_xf.AddRotateXYZOp()
        self.dome = UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light'))
        physics = SHAPES.get('physics', {})
        grip = contact_material(stage, 'item', physics.get('grip_friction', 1.0), 'max')
        self.paths = []
        for i, name in enumerate(ACT_POOL):
            prim = stage.DefinePrim(f'/World/Objects/{name}', 'Xform')
            prim.GetReferences().AddReference(str(ASSETS / ACT_POOL_FILE[name]))
            xf = UsdGeom.Xformable(prim)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*self.parked(i)))
            xf.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
            rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            rb.CreateMaxDepenetrationVelocityAttr(physics.get('max_depenetration_velocity', 1.0))
            rb.CreateSolverPositionIterationCountAttr(physics.get('solver_position_iterations', 32))
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(grip, UsdShade.Tokens.strongerThanDescendants, 'physics')
            self.paths.append(f'/World/Objects/{name}')
        self.pending, self.settle, self.seq, self.ready_pub, self.bodies = None, 0, -1, None, None

    @staticmethod
    def parked(i):
        return (-3.0, -3.0 + 0.4 * i, 0.002)  # 바닥(±4 m) 안, 로봇에서 멀리

    @staticmethod
    def dress_robot(stage, robot_prims):
        """실물처럼 보이게: 손목·그리퍼(실물은 검은 3D 프린트)는 어둡게, URDF 의 1 cm 끝점 표시 상자는 숨김."""
        dark = UsdShade.Material.Define(stage, '/World/Looks/robot_dark')
        sh = UsdShade.Shader.Define(stage, '/World/Looks/robot_dark/pbr')
        sh.CreateIdAttr('UsdPreviewSurface')
        sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.04, 0.04, 0.045))
        sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.7)
        dark.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
        for prim in robot_prims:
            name, parent = prim.GetName(), prim.GetParent().GetName()
            if prim.IsA(UsdGeom.Cube) and parent == 'link5':
                cube = UsdGeom.Cube(prim)
                if cube.GetSizeAttr().Get() == 1 and any(
                        op.GetOpName() == 'xformOp:scale' and max(op.Get()) <= 0.011 for op in cube.GetOrderedXformOps()):
                    UsdGeom.Imageable(prim).MakeInvisible()  # end_effector 표시 상자
            elif prim.IsA(UsdGeom.Mesh) and parent in ('link5', 'gripper_left_link', 'gripper_right_link') \
                    and 'D435' not in name and '_col' not in name:
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(dark, UsdShade.Tokens.strongerThanDescendants)

    def set_floor(self, i):
        UsdShade.MaterialBindingAPI.Apply(self.mesh.GetPrim()).Bind(self.materials[i % len(self.materials)])

    def connect(self, node):
        from isaacsim.core.experimental.prims import RigidPrim
        from std_msgs.msg import String, Int32
        self.bodies = RigidPrim(self.paths)
        self.ready_pub = node.create_publisher(Int32, '/sim/act_data/ready', 10)
        self.Int32 = Int32
        node.create_subscription(String, '/sim/act_data/reset', lambda m: setattr(self, 'pending', m.data), 10)

    def step(self):
        import numpy as np
        if self.pending is not None:
            req, self.pending = json.loads(self.pending), None
            poses = req.get('poses', {})
            pos, quat = [], []
            for i, name in enumerate(ACT_POOL):
                p = poses.get(name)
                pos.append(p[:3] if p else self.parked(i))
                quat.append(p[3:7] if p else [1, 0, 0, 0])
            self.bodies.set_world_poses(np.array(pos, dtype=np.float32), np.array(quat, dtype=np.float32))
            z = np.zeros((len(ACT_POOL), 3), dtype=np.float32)
            self.bodies.set_velocities(z, z)
            if 'floor' in req:
                self.set_floor(int(req['floor']))
            if 'dome' in req:
                self.dome.GetIntensityAttr().Set(float(req['dome']))
            if 'tint' in req:
                self.dome.GetColorAttr().Set(Gf.Vec3f(*req['tint']))
            if 'sun' in req:
                inten, elev, azim = req['sun']
                self.sun.GetIntensityAttr().Set(float(inten))
                self.sun_rot.Set(Gf.Vec3f(0.0, 90.0 - float(elev), float(azim)))
            self.seq, self.settle = int(req.get('seq', 0)), 30  # 약 0.5 s 가라앉힘
        elif self.settle > 0:
            self.settle -= 1
            if self.settle == 0:
                self.ready_pub.publish(self.Int32(data=self.seq))


# ---------------------------------------------------------------- 평가용 실제 위치
class GroundTruth:
    """시뮬레이션 실제 위치 (world = 시작 odom). 오도메트리 오차·배치 오차 평가용. 로봇 제어에는 쓰지 않는다.

    /sim/ground_truth/base    geometry_msgs/PoseStamped   articulation root(base) 의 world 자세
    /sim/ground_truth/objects std_msgs/String (JSON)      {이름: [x, y, z]}
    물리 엔진 값은 USD 가 아니라 Fabric 에 있으므로 Articulation / XformPrim API 로 읽는다 (upstream ros_io 와 같음).
    """

    def __init__(self, node, body, names):
        from geometry_msgs.msg import PoseStamped
        from isaacsim.core.experimental.prims import XformPrim
        from std_msgs.msg import String
        self.PoseStamped, self.String, self.body, self.names = PoseStamped, String, body, names
        base = '/World/Project3/Items/' if PROJECT3 else '/World/Objects/'  # ACT_DATA 도 /World/Objects
        self.objects = XformPrim([base + n for n in names])
        self.base_pub = node.create_publisher(PoseStamped, '/sim/ground_truth/base', 10)
        self.obj_pub = node.create_publisher(String, '/sim/ground_truth/objects', 10)
        self.pose_pub = node.create_publisher(String, '/sim/ground_truth/object_poses', 10)  # [x,y,z,qw,qx,qy,qz]

    def publish(self, now):
        from builtin_interfaces.msg import Time
        stamp = Time(sec=int(now), nanosec=int((now % 1) * 1e9))
        pos, quat = self.body.get_world_poses()
        (x, y, z), (w, qx, qy, qz) = map(float, pos.numpy()[0]), map(float, quat.numpy()[0])
        msg = self.PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp, 'world'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = w, qx, qy, qz
        self.base_pub.publish(msg)
        opos, oquat = self.objects.get_world_poses()
        objs = {n: [round(float(v), 4) for v in p] for n, p in zip(self.names, opos.numpy())}
        self.obj_pub.publish(self.String(data=json.dumps(objs)))
        poses = {n: [round(float(v), 4) for v in list(p) + list(q)]
                 for n, p, q in zip(self.names, opos.numpy(), oquat.numpy())}
        self.pose_pub.publish(self.String(data=json.dumps(poses)))


# ---------------------------------------------------------------- 장면
def build():
    args.output.mkdir(parents=True, exist_ok=True)
    # 그리퍼 강성 (objects.json physics.gripper_stiffness, 기본 = upstream sim/scene.py 의 150).
    # 150 이면 물품을 쥘 때 목표(-0.009)와 실제 차이가 약 15 mm 라 조이는 힘이 약 2.3 N 이고, 운반 중 차체가
    # 까딱일 때 물품이 손 안에서 밀려 떨어졌다 (truth.jsonl). 1000 은 손가락이 물체를 파고들었다. 조정 중 (todo 10-3)
    grip_k = SHAPES.get('physics', {}).get('gripper_stiffness', 150.)
    robot_usd = URDFImporter(URDFImporterConfig(
        urdf_path=str(args.urdf.resolve()), usd_path=str(args.output.resolve() / 'converted'),
        merge_fixed_joints=True, fix_base=ACT_DATA, run_asset_transformer=False,  # ACT_DATA: 차체 고정 (팔 반동에 밀림)
        joint_target_type={'wheel_.*': 'velocity', 'joint[1-4]': 'position', 'gripper_left_joint': 'position'},
        override_joint_stiffness={'wheel_.*': 0., 'joint[1-4]': 200. if ACT_DATA else 20., 'gripper_left_joint': grip_k},
        override_joint_damping={'wheel_.*': 1., 'joint[1-4]': 10. if ACT_DATA else 1., 'gripper_left_joint': 5.})).import_urdf()
    # ACT_DATA: 관절 강성 20 이면 팔을 뻗을 때 중력으로 끝이 약 2 cm 처짐 (실물 서보는 거의 안 처짐) → 200
    asset = args.output.resolve() / 'waffle.usda'
    Sdf.Layer.FindOrOpen(robot_usd).Export(str(asset))
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    world = UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(world.GetPrim())
    robot = stage.DefinePrim('/World/Robot', 'Xform')
    robot.GetReferences().AddReference(str(asset))
    sx, sy, syaw = SCENARIO['robot_start']
    xf = UsdGeom.Xformable(robot)
    xf.AddTranslateOp().Set(Gf.Vec3d(sx, sy, 0))
    xf.AddRotateZOp().Set(math.degrees(syaw))
    prims = list(Usd.PrimRange(robot))
    root = next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    base = next(p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName() == 'base_footprint')
    base = str(base.GetPath())
    UsdPhysics.Scene.Define(stage, '/World/Physics')
    bind_contacts(stage, prims, base)
    # 그리퍼 힘 제한: 목표를 물체 안쪽으로 주면 강성만큼 힘이 커져 손가락이 물체를 파고들고(관절값이 '완전히 닫힘'),
    # 열어도 물체가 빠지지 않았다. 실물은 전류 제한으로 힘이 작으므로 최대 힘을 둔다.
    grip_force = SHAPES.get('physics', {}).get('gripper_max_force_n', 8.0)
    for prim in prims:
        if prim.GetName() in ('gripper_left_joint', 'gripper_right_joint') and prim.IsA(UsdPhysics.Joint):
            UsdPhysics.DriveAPI.Apply(prim, 'linear').CreateMaxForceAttr(grip_force)
            print(f'[recycle_scene] {prim.GetPath()} 최대 힘 {grip_force} N', flush=True)
    # 팔 최대 토크: URDF effort 가 1 N·m 라 팔을 앞으로 숙인 자세(joint2 ≈ 1.2 rad)에서 들어 올리지 못했다
    # (12-07 act_data: 누운 물체 0/42, joint2 만 0.2 rad 덜 감). objects.json physics.arm_max_torque_nm 이 있으면 그 값
    arm_torque = SHAPES.get('physics', {}).get('arm_max_torque_nm')
    if arm_torque:
        for prim in prims:
            if prim.GetName() in ('joint1', 'joint2', 'joint3', 'joint4') and prim.IsA(UsdPhysics.Joint):
                drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
                old = drive.GetMaxForceAttr().Get()
                drive.CreateMaxForceAttr().Set(float(arm_torque))
                print(f'[recycle_scene] {prim.GetPath()} 최대 토크 {old} → {arm_torque} N·m', flush=True)
    if not args.keep_base_friction:
        # Isaac 에서 차체가 앞으로 약 8.5° 기울어 앞 모서리가 바닥에 닿고, 회전할 때 끌려 바퀴가 미끄러진다
        # (오도메트리 yaw 오차). 실물에는 없는 접촉이므로 차체 쪽 충돌형상을 모두 마찰 0 으로 둔다.
        slick = contact_material(stage, 'base_slick', 0., 'min')
        for prim in prims:
            if prim.HasAPI(UsdPhysics.CollisionAPI) and str(prim.GetParent().GetPath()) == base:
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(slick, UsdShade.Tokens.weakerThanDescendants, 'physics')
    # 손가락 접촉 마찰 (objects.json physics.grip_friction, combine max → 물품 쪽 값보다 크면 이 값). 실물과 무관
    finger = contact_material(stage, 'finger', SHAPES.get('physics', {}).get('grip_friction', 1.0), 'max')
    for prim in prims:
        if prim.GetName() in ('gripper_left_link', 'gripper_right_link'):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(finger, UsdShade.Tokens.strongerThanDescendants, 'physics')
            print(f'[recycle_scene] {prim.GetPath()} 마찰 {SHAPES.get("physics", {}).get("grip_friction", 1.0)}', flush=True)
    UsdLux.DomeLight.Define(stage, '/World/Light').CreateIntensityAttr(800)
    act_data = None
    if PROJECT3:
        add_project3(stage)
    elif ACT_DATA:
        act_data = ActData(stage)
        ActData.dress_robot(stage, list(Usd.PrimRange(robot)))
    else:
        for name, xyz, size in [('Floor', (0, 0, -.05), (6, 6, .1)), ('Back', (-2, 0, .22), (.1, 4, .44)),
                                ('Front', (2, 0, .22), (.1, 4, .44)), ('Left', (0, 2, .22), (4, .1, .44)),
                                ('Right', (0, -2, .22), (4, .1, .44)), ('Block', (1, .4, .18), (.4, .3, .36))]:
            static_box(stage, '/World/' + name, xyz, size)
        grip = contact_material(stage, 'object', 1.0, 'max')
        for obj in SCENARIO['objects']:
            add_object(stage, obj, grip)
        for b in SCENARIO['bins']:
            add_bin(stage, b)
    cameras = {s: camera_reader(stage, base, s) for s in ('color', 'depth')}
    color_product, _, f = cameras['color']
    aligned = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    aligned.attach(color_product)
    cameras['aligned_depth_to_color'] = (color_product, aligned, f)
    stage.GetRootLayer().Export(str(args.output.resolve() / 'scene.usda'))
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(5):
        app.update()
    body = Articulation(str(root.GetPath()))
    bridge = RosIO(body, cameras, fixed_transform('base_scan'))
    names = ACT_POOL if ACT_DATA else [o['name'] for o in SCENARIO['objects']]
    truth = GroundTruth(bridge.node, body, names)
    if act_data is not None:
        act_data.connect(bridge.node)
    print('[recycle_scene] 준비 완료: 물체 %d, 수거함 %d' % (len(SCENARIO['objects']), len(SCENARIO['bins'])),
          flush=True)
    count = 0
    try:
        while app.is_running() and (args.steps == 0 or count < args.steps):
            app.update()
            bridge.step(timeline.get_current_time(), count)
            if act_data is not None:
                act_data.step()
            if count % 6 == 0:  # 약 10 Hz
                truth.publish(timeline.get_current_time())
            count += 1
    finally:
        bridge.close()


try:
    build()
except Exception:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
