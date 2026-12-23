import csv
from math import atan2, cos, sin
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient

csv_file = Path(__file__).resolve().parent / "runs" / "astar_path.csv"
if not csv_file.is_file():
    raise SystemExit("找不到生成的路径。请先运行 python3 astar_plan.py。")
with csv_file.open(newline="") as f:
    points = [(float(row["x"]), float(row["y"])) for row in csv.DictReader(f)]

if len(points) < 2:
    raise SystemExit("路径至少需要两个点。")

goal = FollowPath.Goal()
goal.path.header.frame_id = "map"

for i, (x, y) in enumerate(points):
    if i < len(points) - 1:
        nx, ny = points[i + 1]
        yaw = atan2(ny - y, nx - x)
    # 最后一个点沿用上一段的方向。
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = sin(yaw / 2)
    pose.pose.orientation.w = cos(yaw / 2)
    goal.path.poses.append(pose)

rclpy.init()
node = rclpy.create_node("follow_my_astar")
try:
    client = ActionClient(node, FollowPath, "/follow_path")
    if not client.wait_for_server(timeout_sec=5.0):
        raise SystemExit("找不到 /follow_path，请检查仿真和 Nav2 是否启动。")

    sent = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
    if not sent.done():
        raise SystemExit("等待接单超时，先检查仿真，不要重复发送。")
    handle = sent.result()
    if not handle.accepted:
        raise SystemExit("控制器没有接受这条路径。")

    print(f"控制器已接收 A* 路径，共 {len(points)} 个点。", flush=True)
    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result, timeout_sec=90.0)
    if not result.done():
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        raise SystemExit("跟踪超时，已请求取消。请在 Gazebo 确认车是否停下。")

    reply = result.result()
    name = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
    print("跟踪结果：", name.get(reply.status, reply.status))
    print("控制器错误码：", getattr(reply.result, "error_code", "未提供"))
finally:
    node.destroy_node()
    rclpy.shutdown()
