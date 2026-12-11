import glob, math, os, time, yaml, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
f = sorted(glob.glob(os.path.expanduser("~/.ros/recycle_navigation/last_pose_*.yaml")), key=os.path.getmtime)[-1]
d = yaml.safe_load(open(f))
rclpy.init(); n = rclpy.create_node("set_pose"); pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
m = PoseWithCovarianceStamped(); m.header.frame_id = "map"
m.pose.pose.position.x = float(d["x"]); m.pose.pose.position.y = float(d["y"])
m.pose.pose.orientation.z = math.sin(d["yaw"] / 2); m.pose.pose.orientation.w = math.cos(d["yaw"] / 2)
m.pose.covariance[0] = m.pose.covariance[7] = 0.05; m.pose.covariance[35] = 0.05
for _ in range(5):
    m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); rclpy.spin_once(n, timeout_sec=0.2); time.sleep(0.3)
time.sleep(2); print("초기 위치 지정", f, d)
