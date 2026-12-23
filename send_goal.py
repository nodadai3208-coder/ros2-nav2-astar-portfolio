import argparse
import csv
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


def navigate(node, x, y):
    # 连接刚才用终端命令测试过的同一个导航接口。
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    if not client.wait_for_server(timeout_sec=5.0):
        return "NO_SERVER"

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.w = 1.0

    # 接单不等于到达，之后还要等任务结果。
    sent = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
    if not sent.done():
        return "NO_REPLY"

    handle = sent.result()
    if not handle.accepted:
        return "REJECTED"
    print("Nav2 已接单，等待到达……", flush=True)

    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result, timeout_sec=60.0)
    if not result.done():
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        return "TIMEOUT_CANCEL_REQUESTED"

    return {
        GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
        GoalStatus.STATUS_ABORTED: "ABORTED",
        GoalStatus.STATUS_CANCELED: "CANCELED",
    }.get(result.result().status, "UNKNOWN")


parser = argparse.ArgumentParser()
parser.add_argument("x", type=float)
parser.add_argument("y", type=float)
parser.add_argument("--scene", default="baseline")
args = parser.parse_args()

rclpy.init()
node = rclpy.create_node("my_nav_test")
start = time.monotonic()
try:
    status = navigate(node, args.x, args.y)
    seconds = round(time.monotonic() - start, 2)
    runs_dir = Path(__file__).resolve().parent / "runs"
    runs_dir.mkdir(exist_ok=True)
    with (runs_dir / "nav_results.csv").open("a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        if f.tell() == 0:
            writer.writerow(["scene", "x", "y", "status", "wall_seconds"])
        writer.writerow([args.scene, args.x, args.y, status, seconds])
    print(f"结果：{status}，耗时 {seconds} 秒，已写入 runs/nav_results.csv")
finally:
    node.destroy_node()
    rclpy.shutdown()

