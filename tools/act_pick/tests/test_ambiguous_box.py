# 12-08 실물 탐지 기록의 상자들
import sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from act_pick_server import ambiguous_box

carton = [506, 84, 568, 200]
assert ambiguous_box(carton, 640, []) is None
assert ambiguous_box([506, 83, 568, 199], 640, [carton]) == "other_class"
assert ambiguous_box([248, 0, 284, 22], 640, []) == "sliver"
assert ambiguous_box([0, 132, 56, 252], 640, []) == "side_clipped"
assert ambiguous_box([380, 0, 426, 125], 640, []) is None  # 위가 닿아도 큰 페트병은 남긴다
print("ok")

from act_pick_server import claimed_by_higher
seen = [(0.0, "carton", (0.0, -0.96))]
assert claimed_by_higher("pet", (0.01, -0.96), seen, 10.0)      # 12-08: 종이팩이 pet 으로 다시 잡힘
assert claimed_by_higher("can", (0.01, -0.96), seen, 10.0)
assert not claimed_by_higher("carton", (0.01, -0.96), seen, 10.0)
assert not claimed_by_higher("pet", (-0.27, -0.50), seen, 10.0)
assert not claimed_by_higher("pet", (0.01, -0.96), seen, 200.0)
print("ok2")

from act_pick_server import height_mismatch
bottle, juice = [413, 120, 478, 254], [330, 82, 375, 201]
assert height_mismatch("carton", bottle, 0.18) == "tall_for_carton"
assert height_mismatch("pet", bottle, 0.18) is None
assert height_mismatch("pet", juice, 0.135) == "short_for_pet"
assert height_mismatch("carton", juice, 0.135) is None
assert height_mismatch("carton", [100, 200, 260, 260], 0.20) is None  # 누운 모양
assert height_mismatch("pet", [380, 0, 426, 125], 0.15) is None       # 위가 잘림
print("ok3")
assert height_mismatch("can", bottle, 0.18) == "tall_for_can"
assert height_mismatch("can", juice, 0.146) is None
print("ok4")

import numpy as np
from act_pick_server import red_share
pic = np.zeros((100, 100, 3), np.uint8)
pic[:] = (30, 30, 200)   # 빨강 (BGR)
assert red_share(pic, [10, 10, 90, 90]) > 0.9
pic[:] = (20, 210, 240)  # 노랑
assert red_share(pic, [10, 10, 90, 90]) == 0.0
print("ok5")

from types import SimpleNamespace
from act_pick_server import ActPickServer
lim = SimpleNamespace(det_min_range=0.2, det_max_range=2.5, det_max_width=0.15, det_max_height=0.28)
assert ActPickServer.reject_reason(lim, 0.54, 0.159, 0.086, "pet") == ""      # 12-13 누운 페트 (가로)
assert ActPickServer.reject_reason(lim, 1.44, 0.295, 0.1, "pet") == "wide"    # 골판지 크기는 계속 버림
assert ActPickServer.reject_reason(lim, 0.33, 0.200, 0.311, "can") == "wide"  # 화면 반을 덮는 상자
print("ok6")

import time
import numpy as np
srv = SimpleNamespace(lock=__import__("threading").Lock(), st={})
now = time.monotonic()
srv.st["solo_shape"] = [(now, np.array([0.25, 0.0]), 0.06), (now, np.array([0.25, 0.01]), 0.14)]
assert ActPickServer.posture(srv, np.array([0.26, 0.0]), [300, 150, 380, 330])[0] is False   # 한 번 높게 → 세움
srv.st["solo_shape"] = [(now, np.array([0.25, 0.0]), 0.06)]
assert ActPickServer.posture(srv, np.array([0.26, 0.0]), [300, 150, 380, 330])[0] is True    # 낮게만 → 누움 (상자는 세운 모양 2.25)
srv.st["solo_shape"] = [(now, np.array([0.60, 0.0]), 0.06)]                                   # 다른 물체 값 → 상자 모양
assert ActPickServer.posture(srv, np.array([0.26, 0.0]), [305, 185, 392, 365])[0] is True     # 2.07 < 2.2
assert ActPickServer.posture(srv, np.array([0.26, 0.0]), [300, 100, 360, 280])[0] is False    # 3.0
print("ok7")
