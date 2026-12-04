"""노드가 등록하는 콜백(self.<이름>)이 클래스에 실제로 있는지 (ROS 없이 소스만 검사).

vlm_verifier 가 지워진 on_check 를 /recycle/vlm_check 서비스로 등록해 시작하자마자 죽은 일(12-04 리뷰)이 다시 없도록.
"""
import ast
import os

import pytest

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'recycle_perception_py')
NODES = ['vlm_verifier_node.py', 'sim_color_detector_node.py']
REGISTER = {'create_service', 'create_subscription', 'create_timer', 'create_wall_timer'}


@pytest.mark.parametrize('name', NODES)
def test_registered_callbacks_exist(name):
    tree = ast.parse(open(os.path.join(PKG, name), encoding='utf-8').read())
    for cls in (n for n in tree.body if isinstance(n, ast.ClassDef)):
        methods = {f.name for f in cls.body if isinstance(f, ast.FunctionDef)}
        for call in (n for n in ast.walk(cls) if isinstance(n, ast.Call)):
            if isinstance(call.func, ast.Attribute) and call.func.attr in REGISTER:
                for arg in call.args:
                    if isinstance(arg, ast.Attribute) and isinstance(arg.value, ast.Name) and arg.value.id == 'self':
                        assert arg.attr in methods, f'{name}: {cls.name}.{arg.attr} 가 없음 ({call.func.attr})'
