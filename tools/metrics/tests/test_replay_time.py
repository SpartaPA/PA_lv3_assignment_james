"""replay_check.msg_time: header.stamp 가 없거나 0 이면 bag 받은 시각으로 (ROS 없이 실행)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
import replay_check  # noqa: E402


def test_stamp_used_when_set():
    m = {'header': {'stamp': {'sec': 10, 'nanosec': 500000000}}, '_bag_t': 99.0}
    assert replay_check.msg_time(m) == 10.5


def test_zero_stamp_falls_back_to_bag_time():
    # 팔 궤적 명령은 header.stamp 0 (= 바로 실행) 으로 오는 경우가 많다
    m = {'header': {'stamp': {'sec': 0, 'nanosec': 0}}, '_bag_t': 42.0}
    assert replay_check.msg_time(m) == 42.0


def test_missing_stamp_falls_back_to_bag_time():
    assert replay_check.msg_time({'_bag_t': 7.0}) == 7.0
