"""떠 있는 노드들의 설정값을 한 노드로 읽는다 (preflight 용).

12-11: 값마다 `ros2 param get` 을 새로 띄우면 새 참가자가 노드를 찾는 데만 6 s 넘게 걸려 '응답 없음' 경고가 11 건 났다.
한 참가자가 한 번 찾고 노드별 get_parameters 를 함께 보낸다.
사용: param_read.py 대기초 /node:key [/node:key ...] → 줄마다 값 (못 읽으면 ?)
"""
import sys
import time

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy


def value(v):
    t = v.type
    if t == ParameterType.PARAMETER_BOOL:
        return str(v.bool_value)
    if t == ParameterType.PARAMETER_INTEGER:
        return str(v.integer_value)
    if t == ParameterType.PARAMETER_DOUBLE:
        return str(v.double_value)
    if t == ParameterType.PARAMETER_STRING:
        return v.string_value
    return '?'


def main():
    wait = float(sys.argv[1])
    items = [a.split(':', 1) for a in sys.argv[2:]]
    rclpy.init()
    node = rclpy.create_node('preflight_param_read')
    deadline = time.monotonic() + wait
    by_node = {}
    for n, k in items:
        by_node.setdefault(n, []).append(k)
    clients = {n: node.create_client(GetParameters, n + '/get_parameters') for n in by_node}
    futures, sent, got = {}, {}, {}
    while time.monotonic() < deadline and len(got) < len(by_node):
        now = time.monotonic()
        for n, c in clients.items():
            # 서비스가 보인 직후 보낸 요청은 응답 길이 아직 안 이어져 답이 사라질 수 있다 → 3 s 안에 답 없으면 다시 보냄
            if n not in got and c.service_is_ready() and now - sent.get(n, -1e9) > 3.0:
                futures[n] = c.call_async(GetParameters.Request(names=by_node[n]))
                sent[n] = now
        rclpy.spin_once(node, timeout_sec=0.1)
        for n, f in futures.items():
            if n not in got and f.done() and f.result() is not None:
                got[n] = dict(zip(by_node[n], (value(v) for v in f.result().values)))
    for n, k in items:
        print(got.get(n, {}).get(k, '?'))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
