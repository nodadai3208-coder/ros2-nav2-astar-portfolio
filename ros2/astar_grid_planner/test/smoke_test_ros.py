"""Run the built C++ node against synthetic ROS inputs on an isolated local domain."""

import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


def wait_until(node, condition, description):
    deadline = time.monotonic() + 8.0
    while not condition():
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Timed out: {description}")
        rclpy.spin_once(node, timeout_sec=0.1)


def main():
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python3 smoke_test_ros.py /path/to/astar_node")

    os.environ["ROS_DOMAIN_ID"] = "173"
    if os.environ.get("ROS_DISTRO") == "humble":
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
    else:
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    rclpy.init(args=[])
    node = rclpy.create_node("astar_smoke_fixture")
    process = None
    try:
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        map_pub = node.create_publisher(OccupancyGrid, "/astar_smoke/map", retained)
        goal_pub = node.create_publisher(PoseStamped, "/astar_smoke/astar/goal", 10)
        paths = []
        path_sub = node.create_subscription(Path, "/astar_smoke/astar/path", paths.append, retained)
        static_tf = StaticTransformBroadcaster(node)

        stamp = node.get_clock().now().to_msg()
        grid = OccupancyGrid()
        grid.header.frame_id = "astar_smoke_map"
        grid.header.stamp = stamp
        grid.info.resolution = 1.0
        grid.info.width = 5
        grid.info.height = 3
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 7 + [100] + [0] * 7
        map_pub.publish(grid)

        tf = TransformStamped()
        tf.header = grid.header
        tf.child_frame_id = "astar_smoke_base"
        tf.transform.translation.x = 1.5
        tf.transform.translation.y = 1.5
        tf.transform.rotation.w = 1.0
        static_tf.sendTransform(tf)

        process = subprocess.Popen([
            sys.argv[1], "--ros-args", "-r", "__ns:=/astar_smoke",
            "-p", "base_frame:=astar_smoke_base",
        ])
        wait_until(node, lambda: path_sub.get_publisher_count() > 0 and
                   goal_pub.get_subscription_count() > 0, "planner ROS interfaces")

        goal = PoseStamped()
        goal.header = grid.header
        goal.pose.position.x = 3.5
        goal.pose.position.y = 1.5
        goal.pose.orientation.w = 1.0
        deadline = time.monotonic() + 8.0
        # Discovery of map, goal and /tf_static occurs independently.
        while not any(p.poses for p in paths) and time.monotonic() < deadline:
            goal_pub.publish(goal)
            attempt_until = time.monotonic() + 0.3
            while not any(p.poses for p in paths) and time.monotonic() < attempt_until:
                rclpy.spin_once(node, timeout_sec=0.05)
        path = next((p for p in paths if p.poses), None)
        if path is None or path.header.frame_id != grid.header.frame_id:
            raise RuntimeError("Expected a path in the synthetic map frame")
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        if len(points) != 5 or points[0] != (1.5, 1.5) or points[-1] != (3.5, 1.5):
            raise RuntimeError(f"Expected a four-step detour, got {points}")
        if (2.5, 1.5) in points:
            raise RuntimeError("Path crossed the blocked cell")

        count = len(paths)
        goal.pose.position.x = 2.5
        goal_pub.publish(goal)
        wait_until(node, lambda: any(not p.poses for p in paths[count:]), "blocked goal clears path")
        print("ROS smoke test passed: retained map + TF + goal -> detour; blocked goal clears it.")
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
