#!/usr/bin/env python3
"""JetAcker / ROS 2 Humble: one supervised, short Nav2 FollowPath test."""

import math
import time
from collections import Counter

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


MAX_SPEED = 0.25  # m/s: refuse higher controller settings; do not modify them.
MIN_DISTANCE = 3.3  # m
TARGET_DISTANCE = 3.5
MAX_DISTANCE = 3.7
RUN_TIMEOUT = 50.0
MAX_SCAN_GAP = 0.75
MAX_LATERAL = 0.12  # m relative to the requested straight line
MAX_YAW = math.radians(18)


def degrees(angle):
    return math.degrees(math.atan2(math.sin(angle), math.cos(angle)))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def project(x, y, start, heading):
    dx, dy = x - start[0], y - start[1]
    c, s = math.cos(heading), math.sin(heading)
    return dx * c + dy * s, -dx * s + dy * c


def check_route(start, tx, ty, path):
    distance = math.hypot(tx - start[0], ty - start[1])
    heading = math.atan2(ty - start[1], tx - start[0])
    if not MIN_DISTANCE <= distance <= MAX_DISTANCE:
        raise RuntimeError(
            f"目标距离 {distance:.2f} m；请选择正前方约 {TARGET_DISTANCE:.1f} m 的点"
            f"（允许 {MIN_DISTANCE:.1f}–{MAX_DISTANCE:.1f} m）。"
        )
    if abs(degrees(heading - start[2])) > 12:
        raise RuntimeError("选点偏离当前地图车头方向超过 12°，不是这次要测的直行。")
    if path is None:
        return distance, heading, None
    if path.header.frame_id != "map" or len(path.poses) < 2:
        raise RuntimeError("规划器未返回可用的 map 路径。")
    previous = -math.inf
    worst = 0.0
    for pose in path.poses:
        p = pose.pose.position
        along, side = project(p.x, p.y, start, heading)
        if (
            not all(map(math.isfinite, (along, side)))
            or pose.header.frame_id not in ("", "map")
            or along < previous - 0.025
            or not -0.10 <= along <= distance + 0.10
            or abs(degrees(yaw(pose.pose.orientation) - heading)) > 30
        ):
            raise RuntimeError("规划路径有明显转向、回头或超出短段范围，不执行。")
        previous = max(along, previous)
        worst = max(worst, abs(side))
    first, last = path.poses[0].pose.position, path.poses[-1].pose.position
    if (
        worst > 0.07
        or math.hypot(first.x - start[0], first.y - start[1]) > 0.12
        or math.hypot(last.x - tx, last.y - ty) > 0.12
    ):
        raise RuntimeError(f"规划路径不够直或没有覆盖选定短段（最大横偏 {worst:.2f} m），不执行。")
    return distance, heading, worst


class StraightTest:
    def __init__(self, node):
        self.node = node
        self.point = None
        self.scan_time = -math.inf
        self.scans = 0
        self.command = None
        self.last_forward = -math.inf
        self.bad_command = None
        self.goal_sent_at = math.inf
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, node)
        node.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        node.create_subscription(PointStamped, "/clicked_point", self.on_point, 10)
        node.create_subscription(Twist, "/cmd_vel", self.on_command, qos_profile_sensor_data)
        self.planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
        self.controller = ActionClient(node, FollowPath, "/follow_path")
        self.params = node.create_client(GetParameters, "/controller_server/get_parameters")

    def on_point(self, msg):
        if self.point is None:
            self.point = msg

    def on_scan(self, msg):
        age = (self.node.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if -0.25 <= age <= MAX_SCAN_GAP and msg.ranges:
            self.scan_time = time.monotonic()
            self.scans += 1

    def on_command(self, msg):
        now = time.monotonic()
        self.command = (msg.linear.x, msg.angular.z, now)
        if now >= self.goal_sent_at:
            if msg.linear.x < -0.01:
                self.bad_command = "控制链出现倒车指令"
            elif msg.linear.x > MAX_SPEED + 0.02:
                self.bad_command = "控制链输出超过测试速度上限"
            elif msg.linear.x > 0.005:
                self.last_forward = now

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait(self, future, seconds):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError("ROS 请求超时。")
        return future.result()

    def pose(self, frame):
        t = self.tf.lookup_transform(frame, "base_footprint", Time())
        age = (self.node.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds / 1e9
        if not -1.5 <= age <= 1.0:
            raise RuntimeError(f"{frame} 到车体的 TF 时间不新鲜（{age:.2f} s）。")
        p, q = t.transform.translation, t.transform.rotation
        return p.x, p.y, yaw(q)

    def health(self):
        names = Counter(n for n, ns in self.node.get_node_names_and_namespaces() if ns == "/")
        check = ("odom_publisher", "ros_robot_controller", "scan_to_scan_filter_chain", "map_server", "controller_server", "planner_server")
        duplicates = [f"/{n}" for n in check if names[n] > 1]
        if duplicates:
            raise RuntimeError("发现重复节点，不试跑：" + ", ".join(duplicates))
        count = self.node.count_publishers("/scan")
        if count != 1 or self.scans < 3 or time.monotonic() - self.scan_time > MAX_SCAN_GAP:
            raise RuntimeError(f"未收到稳定的单源 /scan（当前 {count} 个发布者），不试跑。")

    def get_parameters(self, names):
        request = GetParameters.Request(names=names)
        return self.wait(self.params.call_async(request), 3.0).values

    def check_controller(self):
        if not self.params.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("找不到 /controller_server 参数服务。")
        (plugins,) = self.get_parameters(["controller_plugins"])
        if len(plugins.string_array_value) != 1:
            raise RuntimeError("未找到唯一的 Nav2 跟踪控制器，不试跑。")
        name = plugins.string_array_value[0]
        plugin, speed, collision = self.get_parameters(
            [f"{name}.plugin", f"{name}.desired_linear_vel", f"{name}.use_collision_detection"]
        )
        if (
            "RegulatedPurePursuitController" not in plugin.string_value
            or speed.type != ParameterType.PARAMETER_DOUBLE
            or not 0.0 < speed.double_value <= MAX_SPEED
            or not collision.bool_value
        ):
            raise RuntimeError(f"未确认 RPP 碰撞检测开启且速度 ≤ {MAX_SPEED:.2f} m/s，不试跑。当前读取速度：{speed.double_value:.2f} m/s。")
        return name

    def plan(self, point, start):
        tx, ty = point.point.x, point.point.y
        _, heading, _ = check_route(start, tx, ty, None)
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = "map"
        goal.goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.goal.pose.position.x, goal.goal.pose.position.y = tx, ty
        goal.goal.pose.orientation.z = math.sin(heading / 2)
        goal.goal.pose.orientation.w = math.cos(heading / 2)
        handle = self.wait(self.planner.send_goal_async(goal), 3.0)
        if not handle.accepted:
            raise RuntimeError("Nav2 规划器未接单，确认导航已启动并定位。")
        reply = self.wait(handle.get_result_async(), 5.0)
        if reply.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"Nav2 没算出路径，状态码 {reply.status}，车未执行。")
        return reply.result.path, check_route(start, tx, ty, reply.result.path)

    def follow(self, path, controller_id, start, odom_start, distance, heading):
        goal = FollowPath.Goal()
        goal.path, goal.controller_id = path, controller_id
        sent = handle = result = None
        self.goal_sent_at = time.monotonic()
        try:
            sent = self.controller.send_goal_async(goal)
            handle = self.wait(sent, 2.0)
            if not handle.accepted:
                raise RuntimeError("Nav2 控制器拒绝跟踪，未执行。")
            result = handle.get_result_async()
            t0 = last_log = time.monotonic()
            while not result.done():
                rclpy.spin_once(self.node, timeout_sec=0.05)
                now = time.monotonic()
                if now - t0 > RUN_TIMEOUT:
                    raise RuntimeError(f"跟踪超过 {RUN_TIMEOUT:g} 秒，停止测试。")
                if now - self.scan_time > MAX_SCAN_GAP:
                    raise RuntimeError("行驶时 /scan 中断或时间过旧，停止测试。")
                if self.bad_command:
                    raise RuntimeError(self.bad_command + "，停止测试。")
                if now - max(t0, self.last_forward) > 3.0:
                    raise RuntimeError("连续 3 秒没有收到前进速度指令，停止测试。")
                x, y, a = self.pose("map")
                ox, oy, oa = self.pose("odom")
                along, side = project(x, y, start, heading)
                map_degrees, odom_degrees = degrees(a - start[2]), degrees(oa - odom_start[2])
                if now - last_log >= 0.5:
                    velocity = "(未收到)"
                    if self.command and now - self.command[2] < 0.6:
                        velocity = f"{self.command[0]:+.2f} m/s, {self.command[1]:+.2f} rad/s"
                    print(f"前进 {along:+.2f} m  横偏 {side:+.2f} m  航向变化 map={map_degrees:+.1f}°  odom={odom_degrees:+.1f}°  /cmd_vel={velocity}", flush=True)
                    last_log = now
                if abs(side) > MAX_LATERAL or max(abs(map_degrees), abs(odom_degrees)) > math.degrees(MAX_YAW):
                    raise RuntimeError("估计横偏或航向偏差超过阈值，停止测试。")
                if along < -0.10 or along > distance + 0.12 or math.hypot(ox-odom_start[0], oy-odom_start[1]) > distance + 0.15:
                    raise RuntimeError("估计位移超出本次短段，停止测试。")
            status = result.result().status
            if status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f"FollowPath 未成功：状态码 {status}。不会重新发目标。")
            print("FollowPath: SUCCEEDED。只表示达到 Nav2 容差，实际是否走直请看地面参考线。")
            try:
                x, y, _ = self.pose("map")
            except (RuntimeError, TransformException):
                print("结束时没有可用的地图位姿，无法估计终点误差。", flush=True)
            else:
                along, side = project(x, y, start, heading)
                remaining = math.hypot(distance - along, side)
                print(
                    f"结束时地图估计：前进 {along:.2f} m，横偏 {side:+.2f} m，"
                    f"距你点的目标 {remaining:.2f} m（非实测）。",
                    flush=True,
                )
        finally:
            if sent is not None and handle is None:
                try:
                    handle = self.wait(sent, 1.5)
                except Exception:
                    print("没有确认是否接单，请现场确认停车；有异常立即用实车急停或断电。", flush=True)
            if handle is not None and handle.accepted and (result is None or not result.done()):
                try:
                    cancel = self.wait(handle.cancel_goal_async(), 2.0)
                    print("已请求取消。", flush=True)
                    status = self.wait(result or handle.get_result_async(), 2.0).status
                    if not cancel.goals_canceling and status != GoalStatus.STATUS_CANCELED:
                        print(f"取消未生效，返回状态码 {status}；请现场确认停车。", flush=True)
                    elif status == GoalStatus.STATUS_CANCELED:
                        print("控制器确认取消；请现场确认车已停稳。", flush=True)
                except Exception:
                    print("无法确认取消生效，有异常立即用实车急停或断电。", flush=True)

    def run(self):
        print(f"等待选点：RViz 固定坐标系设为 map，点 Publish Point，再点车头正前方约 {TARGET_DISTANCE:.1f} m。", flush=True)
        deadline = time.monotonic() + 60.0
        while self.point is None and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.point is None or self.point.header.frame_id != "map":
            raise RuntimeError("未收到 map 坐标下的 /clicked_point。")
        self.health()
        if not self.planner.wait_for_server(timeout_sec=3.0) or not self.controller.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("找不到 Nav2 规划或跟踪接口。")
        controller_id = self.check_controller()
        start = self.pose("map")
        path, (distance, heading, worst) = self.plan(self.point, start)
        print(f"目标 x={self.point.point.x:.3f}, y={self.point.point.y:.3f}；距离 {distance:.2f} m，规划路径最大横偏 {worst:.2f} m。当前尚未发运动目标。")
        if input("撤销其他导航目标，确认车停稳、直线和终点外有余量、两侧无人无障碍且你能现场停机。确认请输入 RUN：").strip() != "RUN":
            print("未确认，未发运动目标。")
            return
        n = self.scans
        self.spin(0.8)
        self.health()
        if self.scans - n < 3:
            raise RuntimeError("确认后没有收到足够的实时雷达帧，不试跑。")
        current = self.pose("map")
        if math.hypot(current[0]-start[0], current[1]-start[1]) > 0.04 or abs(degrees(current[2]-start[2])) > 4:
            raise RuntimeError("确认期间位姿变了，不使用旧路径。")
        odom_start = self.pose("odom")
        self.follow(path, controller_id, start, odom_start, distance, heading)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("straight_route_test")
    try:
        StraightTest(node).run()
    except KeyboardInterrupt:
        print("手动中断。请现场确认车已停稳。", flush=True)
    except (RuntimeError, TransformException, EOFError) as exc:
        print(f"停止：{exc}", flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
