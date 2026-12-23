#!/usr/bin/env python3
"""One supervised, straight-only FollowPath goal for JetAcker."""

import argparse
import ast
import csv
import json
import math
import sys
import time
from collections import deque
from pathlib import Path

START = (-0.008, 0.015, -3.116)
GOAL = (-3.77015, -0.04457)
TRIAL_DIR = "astar_test_03"
MAX_SPEED = 0.25
MAX_SCAN_AGE = 0.75
STRAIGHT_RESERVE = 0.025
TRACKING_RESERVE_OPTIONS = (0.05, 0.04, 0.03)
STRAIGHT_YAW_LIMIT = math.radians(8)
STRAIGHT_END_RESERVE = 0.04
MAX_STRAIGHT_DISTANCE = 3.95
DIAGNOSE_DISTANCE = 1.0
MAX_GOAL_MISS = 0.10
MAP_CLEARANCE = 0.25
TAIL_OPTIONS = (0.0, -0.035, -0.055, -0.075, -0.095, 0.030, 0.045)
TAIL_START_X = -2.65
RUN_STATUS = (1, 2, 3)  # accepted, executing, canceling


def angle_error(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def along_and_side(x, y, sx, sy, heading):
    dx, dy = x - sx, y - sy
    c, s = math.cos(heading), math.sin(heading)
    return c * dx + s * dy, -s * dx + c * dy


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def straight_path(start, goal, spacing):
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    heading = math.atan2(dy, dx)
    steps = math.ceil(math.hypot(dx, dy) / spacing)
    return [(start[0] + dx * i / steps, start[1] + dy * i / steps, heading)
            for i in range(steps + 1)]


def straight_from_pose(pose, requested_goal):
    if not all(map(math.isfinite, (*pose, *requested_goal))):
        raise RuntimeError("当前位姿或终点无效，未发目标。")
    x, y, heading = pose
    c, s = math.cos(heading), math.sin(heading)
    dx, dy = requested_goal[0] - x, requested_goal[1] - y
    distance = c * dx + s * dy
    if not 0.25 <= distance <= MAX_STRAIGHT_DISTANCE:
        raise RuntimeError(f"目标沿车头方向的距离为 {distance:.2f} m，不在本次直行范围内。")
    end = x + c * distance, y + s * distance
    miss = math.dist(end, requested_goal)
    if miss > MAX_GOAL_MISS:
        raise RuntimeError(f"按当前车头直行会离原终点 {miss*100:.1f} cm；不转向，也不发送偏离目标的路线。")
    return straight_path(pose, end, 0.01), distance


def diagnostic_prefix(path, distance):
    if distance <= DIAGNOSE_DISTANCE:
        return path, distance
    x, y, heading = path[0]
    end = (x + math.cos(heading) * DIAGNOSE_DISTANCE,
           y + math.sin(heading) * DIAGNOSE_DISTANCE)
    return straight_path(path[0], end, 0.01), DIAGNOSE_DISTANCE


def map_correction_side(before, after, odom_xy, heading):
    """Lateral effect of a transform change on the very same point in odom."""
    def in_map(transform):
        x, y, a = transform
        ox, oy = odom_xy
        c, s = math.cos(a), math.sin(a)
        return x + c * ox - s * oy, y + s * ox + c * oy

    return along_and_side(*in_map(after), *in_map(before), heading)[1]


def route(source, tail=0.0):
    with source.open(newline="", encoding="utf-8") as stream:
        raw = [(float(row["x"]), float(row["y"])) for row in csv.DictReader(stream)]
    if not (2 <= len(raw) <= 200 and math.dist(raw[0], START[:2]) <= 0.04
            and math.dist(raw[-1], GOAL) <= 0.04):
        raise RuntimeError(f"CSV 不是本次 {TRIAL_DIR} 原始路线。")

    # Route-specific Hermite curve along the known corridor, not a generic A* smoother.
    knots = (START[:2], (-0.85, -0.025), (-2.13, -0.070), (-3.23, -0.135), GOAL)
    slopes = [math.tan(START[2])] + [
        (c[1] - a[1]) / (c[0] - a[0]) for a, c in zip(knots, knots[2:])
    ] + [-0.34]
    path, kmax = [], 0.0
    for i, ((x, y), (end_x, end_y)) in enumerate(zip(knots, knots[1:])):
        h, m, n = end_x - x, slopes[i], slopes[i + 1]
        p, q = 3 * (end_y - y) - h * (2 * m + n), 2 * (y - end_y) + h * (m + n)
        steps = math.ceil(abs(h) / 0.01)
        for j in range(steps + 1):
            t = j / steps
            px, py = x + h * t, y + h * m * t + p * t**2 + q * t**3
            v = m + (2 * p * t + 3 * q * t**2) / h
            acc = (2 * p + 6 * q * t) / h**2
            # A lateral bump along the same corridor, with zero offset and slope at both ends.
            span = GOAL[0] - TAIL_START_X
            u = (px - TAIL_START_X) / span
            if tail and 0 <= u <= 1:
                py += 16 * tail * u**2 * (1 - u)**2
                v += 32 * tail * u * (1 - u) * (1 - 2 * u) / span
                acc += 32 * tail * (1 - 6 * u + 6 * u**2) / span**2
            point = px, py
            if min(math.dist(point, r) for r in raw) > 0.17:
                raise RuntimeError("平滑路线偏离这份 A* CSV，不试跑。")
            kmax = max(kmax, abs(acc) / (1 + v * v)**1.5)
            if j or not i:
                path.append((*point, math.atan2(-v, -1)))
    radius = 1 / kmax
    if radius < 0.32:
        raise RuntimeError("平滑路线转弯半径不足。")
    return path, radius


def saved_cell_checker(map_file):
    import yaml
    from PIL import Image

    cfg = yaml.safe_load(map_file.read_text(encoding="utf-8"))
    resolution = cfg["resolution"]
    ox, oy, a = cfg["origin"]
    if resolution <= 0 or a != 0:
        raise RuntimeError("保存地图的坐标参数不适用于这次试跑。")
    with Image.open(map_file.parent / cfg["image"]) as image:
        grid = image.convert("L")
    w, h = grid.size
    pixels = grid.load()

    def free(i, j):
        if not (0 <= i < w and 0 <= j < h):
            return False
        gray = pixels[i, h - 1 - j] / 255
        return (gray if cfg["negate"] else 1 - gray) < cfg["free_thresh"]

    return free, resolution, ox, oy


def has_saved_clearance(path, saved_map):
    free, resolution, ox, oy = saved_map
    # Reserve half the maximum sample interval, so clearance also holds between points.
    radius = MAP_CLEARANCE + max(math.dist(p[:2], q[:2]) for p, q in zip(path, path[1:])) / 2
    reach = math.ceil(radius / resolution)
    for x, y, _ in path:
        c, d = math.floor((x - ox) / resolution), math.floor((y - oy) / resolution)
        for i in range(c - reach, c + reach + 1):
            for j in range(d - reach, d + reach + 1):
                if free(i, j):
                    continue
                left, bottom = ox + i * resolution, oy + j * resolution
                dx = max(left - x, 0, x - (left + resolution))
                dy = max(bottom - y, 0, y - (bottom + resolution))
                if dx * dx + dy * dy < radius * radius:
                    return False
    return True


def route_candidates(source, saved_map):
    candidates = []
    for tail in TAIL_OPTIONS:
        try:
            path, radius = route(source, tail)
        except RuntimeError:
            if not tail:
                raise
            continue
        if has_saved_clearance(path, saved_map):
            candidates.append((path, radius, tail))
    if not candidates:
        raise RuntimeError("平滑候选在保存地图上未保持 25 cm 净空。")
    return candidates


class RouteBlocked(RuntimeError):
    pass


def check_costmap(grid, path):
    meta = grid.metadata
    if (grid.header.frame_id != "map" or meta.resolution <= 0.0
            or len(grid.data) != meta.size_x * meta.size_y):
        raise RuntimeError("未取得有效的 map 全局代价地图。")
    ox, oy = meta.origin.position.x, meta.origin.position.y
    theta = yaw(meta.origin.orientation)
    c, s = math.cos(theta), math.sin(theta)
    for px, py, _ in path:
        dx, dy = px - ox, py - oy
        x = math.floor((c * dx + s * dy) / meta.resolution)
        y = math.floor((-s * dx + c * dy) / meta.resolution)
        if not (0 <= x < meta.size_x and 0 <= y < meta.size_y):
            raise RouteBlocked(f"({px:.2f}, {py:.2f}) 超出全局代价地图。")
        value = grid.data[y * meta.size_x + x]
        if value >= 253:
            reason = {253: "碰撞安全区", 254: "障碍", 255: "未知区域"}[value]
            raise RouteBlocked(f"全局代价地图在 ({px:.2f}, {py:.2f}) 标记为{reason}（{value}）。")


def footprint_bounds(footprint, radius, padding, transform):
    if not math.isfinite(padding) or padding < 0:
        raise RuntimeError("Nav2 车身轮廓留边参数无效。")
    try:
        points = ast.literal_eval(footprint.strip() or "[]")
        if points:
            if len(points) < 3:
                raise ValueError
            xs, ys = zip(*((float(x), float(y)) for x, y in points))
        else:
            if not math.isfinite(radius) or radius <= 0:
                raise ValueError
            xs = ys = (-radius, radius)
    except (ValueError, SyntaxError, TypeError) as exc:
        raise RuntimeError("无法读取 Nav2 的车身轮廓或圆形半径。") from exc
    if not all(map(math.isfinite, (*xs, *ys))) or max(xs) <= min(xs) or max(ys) <= min(ys):
        raise RuntimeError("Nav2 的车身轮廓尺寸无效。")
    dx, dy, a = transform
    c, s = math.cos(a), math.sin(a)
    corners = [(dx + c * x - s * y, dy + s * x + c * y)
               for x in (min(xs) - padding, max(xs) + padding)
               for y in (min(ys) - padding, max(ys) + padding)]
    return (min(x for x, _ in corners), max(x for x, _ in corners),
            min(y for _, y in corners), max(y for _, y in corners))


def check_straight_sweep(grid, path, body, tracking_reserve=STRAIGHT_RESERVE):
    """Conservative rectangle swept by the configured body along the straight reference."""
    start, goal = path[0], path[-1]
    distance = math.dist(start[:2], goal[:2])
    angle = start[2]
    c, s = math.cos(angle), math.sin(angle)
    rear, front, right, left = body
    # Cover heading error and cross-track error up to the running cancellation limits.
    angular_reserve = 2 * math.hypot(max(abs(rear), abs(front)), max(abs(right), abs(left))) * math.sin(STRAIGHT_YAW_LIMIT / 2)
    x_min = min(rear, 0) - angular_reserve - STRAIGHT_END_RESERVE
    x_max = distance + max(front, 0) + angular_reserve + STRAIGHT_END_RESERVE
    y_min = min(right, 0) - angular_reserve - tracking_reserve
    y_max = max(left, 0) + angular_reserve + tracking_reserve
    meta = grid.metadata
    ox, oy = meta.origin.position.x, meta.origin.position.y
    theta = yaw(meta.origin.orientation)
    gc, gs = math.cos(theta), math.sin(theta)
    r = meta.resolution
    for tx in (x_min, x_max):
        for ty in (y_min, y_max):
            dx, dy = start[0] + c * tx - s * ty - ox, start[1] + s * tx + c * ty - oy
            gx, gy = (gc * dx + gs * dy) / r, (-gs * dx + gc * dy) / r
            if not (0 <= gx < meta.size_x and 0 <= gy < meta.size_y):
                raise RouteBlocked("直行时车身扫过范围超出实时地图。")
    cell_half = r * (abs(math.cos(theta - angle)) + abs(math.sin(theta - angle))) / 2
    for index, value in enumerate(grid.data):
        if value < 254:
            continue  # 253 is already checked along the path center, not counted twice.
        j, i = divmod(index, meta.size_x)
        gx, gy = (i + 0.5) * r, (j + 0.5) * r
        x, y = ox + gc * gx - gs * gy, oy + gs * gx + gc * gy
        dx, dy = x - start[0], y - start[1]
        along, side = c * dx + s * dy, -s * dx + c * dy
        if (x_min - cell_half <= along <= x_max + cell_half
                and y_min - cell_half <= side <= y_max + cell_half):
            raise RouteBlocked(f"直行车身范围碰到实时地图格 ({x:.2f}, {y:.2f})，代价 {value}。")


def choose_tracking_reserve(grid, path, body, max_reserve=TRACKING_RESERVE_OPTIONS[0]):
    allowed = tuple(reserve for reserve in TRACKING_RESERVE_OPTIONS if reserve <= max_reserve)
    if not allowed:
        raise RuntimeError("横向跟踪余量上限低于本次允许的最小值，未发目标。")
    last_block = None
    for reserve in allowed:
        try:
            check_straight_sweep(grid, path, body, reserve)
        except RouteBlocked as exc:
            last_block = exc
        else:
            return reserve
    raise RouteBlocked(f"这条直线无法为车身留出至少 3 cm 横向跟踪余量。{last_block}")


def choose_path(grid, candidates):
    first_block = None
    for candidate in candidates:
        try:
            check_costmap(grid, candidate[0])
        except RouteBlocked as exc:
            if first_block is None:
                first_block = exc
        else:
            return candidate
    if len(candidates) == 1:
        raise first_block
    raise RouteBlocked(f"全部 {len(candidates)} 条候选都被当前全局代价地图拦截。首条：{first_block}")


class ScanGate:
    def __init__(self):
        self.good = deque(maxlen=3)
        self.received = 0
        self.last_age = None
        self.empty = 0

    def accept(self, stamp_ns, clock_ns, has_ranges, received_at):
        self.received += 1
        self.last_age = (clock_ns - stamp_ns) / 1e9
        self.empty += not has_ranges
        if not has_ranges or stamp_ns <= 0 or not -0.25 <= self.last_age <= MAX_SCAN_AGE:
            self.good.clear()
            return
        if self.good and stamp_ns == self.good[-1][0]:
            return  # A repeated timestamp does not refresh the watchdog.
        if self.good and stamp_ns < self.good[-1][0]:
            self.good.clear()
        self.good.append((stamp_ns, received_at))

    def ready(self, publishers, now):
        return publishers == 1 and len(self.good) == 3 and now - self.good[0][1] <= MAX_SCAN_AGE

    def stale(self, now):
        return not self.good or now - self.good[-1][1] > MAX_SCAN_AGE

    def why(self, publishers):
        if publishers != 1:
            return f"/scan 发布者有 {publishers} 个，需要恰好 1 个。"
        if self.received == 0:
            return "/scan 有发布者，但脚本没有收到帧。"
        return (f"/scan 收到 {self.received} 帧（空数据 {self.empty} 帧），但没有收到连续的新鲜帧；"
                f"最后一帧时间差（本机 ROS 时钟减雷达时间戳）{self.last_age:+.3f} 秒。")


def main():
    import rclpy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import FollowPath
    from nav2_msgs.srv import GetCostmap
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    parser = argparse.ArgumentParser(description="只跟踪一条直线，不搜索或执行绕行路线。")
    parser.add_argument("--straight-goal-y", type=float, default=GOAL[1],
                        help="仅调整直线终点的 y；最多偏离原终点 0.10 m。")
    parser.add_argument("--diagnose", action="store_true",
                        help="只走原直线前 1 m，记录定位和 AMCL 数据，停车保护保持开启。")
    args = parser.parse_args()
    if not abs(args.straight_goal_y - GOAL[1]) <= 0.10:
        parser.error("终点 y 必须距原选终点不超过 0.10 m。")
    requested_goal = GOAL[0], args.straight_goal_y

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("try_astar_test_03")
    tf = Buffer()
    listener = TransformListener(tf, node)
    follow = ActionClient(node, FollowPath, "/follow_path")
    mapper = node.create_client(GetCostmap, "/global_costmap/get_costmap")
    params = node.create_client(GetParameters, "/controller_server/get_parameters")
    footprint_services = [node.create_client(GetParameters, f"/{name}/{name}/get_parameters")
                          for name in ("global_costmap", "local_costmap")]
    scan_gate = ScanGate()
    cmd, seen, bad_cmd = (0.0, 0.0, -math.inf), {}, None
    driving = False
    send = handle = result = None
    trace = deque(maxlen=600)
    trace_start = latest_amcl = baseline = None
    outcome = "未发送运动目标"

    def scan(msg):
        scan_gate.accept(Time.from_msg(msg.header.stamp).nanoseconds,
                         node.get_clock().now().nanoseconds, bool(msg.ranges), time.monotonic())

    def velocity(msg):
        nonlocal cmd, bad_cmd
        cmd = msg.linear.x, msg.angular.z, time.monotonic()
        if driving and (cmd[0] < -0.01 or cmd[0] > MAX_SPEED + 0.02):
            bad_cmd = "收到倒车或超速指令。"

    def amcl(msg):
        nonlocal latest_amcl
        p = msg.pose.pose
        latest_amcl = {
            "stamp_ns": Time.from_msg(msg.header.stamp).nanoseconds,
            "received_monotonic_s": time.monotonic(),
            "frame": msg.header.frame_id,
            "xy_yaw": (p.position.x, p.position.y, yaw(p.orientation)),
            "var_xy_yaw": tuple(msg.pose.covariance[i] for i in (0, 7, 35)),
        }

    def status_callback(name):
        def on_status(msg):
            seen[name] = any(s.status in RUN_STATUS for s in msg.status_list)
        return on_status

    node.create_subscription(LaserScan, "/scan", scan, qos_profile_sensor_data)
    node.create_subscription(Twist, "/cmd_vel", velocity, qos_profile_sensor_data)
    status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    if args.diagnose:
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", amcl, status_qos)
    for action in ("follow_path", "navigate_to_pose", "navigate_through_poses"):
        node.create_subscription(
            GoalStatusArray, f"/{action}/_action/status",
            status_callback(action),
            status_qos,
        )

    def wait(future, seconds=3.0):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError("ROS 请求超时。")
        return future.result()

    def pose_sample(frame):
        t = tf.lookup_transform(frame, "base_footprint", Time())
        stamp = Time.from_msg(t.header.stamp)
        age = (node.get_clock().now() - stamp).nanoseconds / 1e9
        if not -1.5 <= age <= 1.0:
            raise RuntimeError(f"{frame} 定位时间过旧。")
        p = t.transform.translation
        return (p.x, p.y, yaw(t.transform.rotation)), stamp.nanoseconds

    def pose(frame):
        return pose_sample(frame)[0]

    def map_odom_sample():
        try:
            t = tf.lookup_transform("map", "odom", Time())
        except TransformException:
            return None  # Optional diagnostic, never a substitute for the pose checks.
        p = t.transform.translation
        return {"stamp_ns": Time.from_msg(t.header.stamp).nanoseconds,
                "xy_yaw": (p.x, p.y, yaw(t.transform.rotation))}

    def save_diagnosis():
        last = trace[-1] if trace else None
        if last:
            correction = last["map_odom"]
            shift = "未取得可比较的变换"
            if baseline and correction:
                delta = map_correction_side(baseline["xy_yaw"], correction["xy_yaw"],
                                            last["odom_pose"][:2], trace_start["heading_rad"])
                shift = f"{delta*100:+.1f} cm（同一个里程计点）"
            dt_ms = (last["map_stamp_ns"] - last["odom_stamp_ns"]) / 1e6
            print(f"定位诊断：map→odom 相对起跑的横移 {shift}；地图和里程计 TF 样本时间差 {dt_ms:+.0f} ms。",
                  flush=True)
        output = Path.home() / f"jetacker_straight_diag_{time.strftime('%Y%m%d_%H%M%S')}_{time.time_ns() % 1_000_000_000:09d}.json"
        with output.open("x", encoding="utf-8") as stream:
            json.dump({"outcome": outcome, "start": trace_start, "samples": list(trace)},
                      stream, ensure_ascii=False, indent=2)
        print(f"定位诊断已保存：{output}", flush=True)

    def values(names):
        return wait(params.call_async(GetParameters.Request(names=names))).values

    def wait_ready(deadline):
        tf_error = None
        while True:
            publishers = node.count_publishers("/scan")
            ready = scan_gate.ready(publishers, time.monotonic())
            if ready:
                try:
                    return pose("map"), pose("odom")
                except (RuntimeError, TransformException) as exc:
                    tf_error = exc
            if time.monotonic() >= deadline:
                if not ready:
                    raise RuntimeError(scan_gate.why(publishers))
                raise RuntimeError(f"已收到实时雷达，但等了 6 秒仍没有可用的地图/里程计位姿：{tf_error}")
            # Use a spinning executor so the listener actually collects enough TF history.
            rclpy.spin_once(node, timeout_sec=0.05)

    def body_bounds():
        wait_ready(time.monotonic() + 6.0)
        names = ["footprint", "robot_radius", "footprint_padding", "robot_base_frame"]
        dimensions = []
        for client in footprint_services:
            if not client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("找不到 Nav2 代价地图的车身轮廓参数。")
            shape, radius, pad, frame = wait(client.call_async(GetParameters.Request(names=names))).values
            if not frame.string_value or pad.type not in (2, 3):
                raise RuntimeError("Nav2 没有报告车身参考坐标系或留边参数。")
            padding = pad.double_value if pad.type == 3 else float(pad.integer_value)
            offset = (0.0, 0.0, 0.0)
            if frame.string_value != "base_footprint":
                t = tf.lookup_transform("base_footprint", frame.string_value, Time()).transform
                offset = t.translation.x, t.translation.y, yaw(t.rotation)
            dimensions.append(footprint_bounds(shape.string_value, radius.double_value, padding, offset))
        return (min(b[0] for b in dimensions), max(b[1] for b in dimensions),
                min(b[2] for b in dimensions), max(b[3] for b in dimensions))

    def preflight(path, body, max_reserve=TRACKING_RESERVE_OPTIONS[0]):
        scan_gate.good.clear()  # Require samples processed after this preflight starts.
        deadline = time.monotonic() + 6.0
        wait_ready(deadline)
        grid = wait(mapper.call_async(GetCostmap.Request())).map
        (x, y, a), odom = wait_ready(deadline)
        if any(seen.values()) or (time.monotonic() - cmd[2] <= 0.75 and max(abs(cmd[0]), abs(cmd[1])) > 0.01):
            raise RuntimeError("仍有导航任务或车辆运动指令，先取消并停稳。")
        sx, sy, heading = path[0]
        along, side = along_and_side(x, y, sx, sy, heading)
        if (abs(side) > STRAIGHT_RESERVE or abs(along) > STRAIGHT_END_RESERVE
                or angle_error(a, heading) > math.radians(5)):
            raise RuntimeError(f"生成直线后车的位置或朝向变了（当前 {x:.3f}, {y:.3f}, {a:.3f}），未发目标。")
        # Include the short gap between the live pose and the first planned point.
        bridge = [(x + i / 6 * (sx - x), y + i / 6 * (sy - y), a) for i in range(6)]
        check_costmap(grid, bridge + path)
        reserve = choose_tracking_reserve(grid, path, body, max_reserve)
        return (x, y, a), odom, reserve

    try:
        if not (follow.wait_for_server(timeout_sec=3.0) and mapper.wait_for_service(timeout_sec=3.0)
                and params.wait_for_service(timeout_sec=3.0)):
            raise RuntimeError("缺少 /follow_path、全局代价地图或控制器参数服务，未发目标。")
        names = values(["controller_plugins"])[0].string_array_value
        if len(names) != 1:
            raise RuntimeError("未找到唯一跟踪控制器。")
        name = names[0]
        plugin, speed, collision = values([f"{name}.{s}" for s in
                                         ("plugin", "desired_linear_vel", "use_collision_detection")])
        if ("RegulatedPurePursuitController" not in plugin.string_value or not collision.bool_value
                or not 0 < speed.double_value <= MAX_SPEED):
            raise RuntimeError(f"未确认 RPP 碰撞检查开启、速度不超过 {MAX_SPEED:.2f} m/s：{speed.double_value:.3f} m/s。")
        body = body_bounds()
        current, _ = wait_ready(time.monotonic() + 6.0)
        path, distance = straight_from_pose(current, requested_goal)
        if args.diagnose:
            path, distance = diagnostic_prefix(path, distance)
        sx, sy, heading = path[0]
        target = path[-1][:2]
        _, _, initial_reserve = preflight(path, body)
        goal_text = ("定位诊断：只执行这条直线的起始段；" if args.diagnose else
                     f"相对原终点偏 {math.dist(target, GOAL) * 100:.1f} cm；")
        print(f"从当前位置 ({sx:.3f}, {sy:.3f}) 沿当前朝向直行约 {distance:.2f} m，终点 ({target[0]:.3f}, {target[1]:.3f})，"
              f"{goal_text}"
              f"横向跟踪余量 {initial_reserve*100:.0f} cm；代价地图检查通过，车还没动。", flush=True)
        if input("确认现场路线空旷、两侧无人、可随时停机后输入 RUN：").strip() != "RUN":
            print("未发运动目标。")
            return 0
        try:
            map_start, odom, reserve = preflight(path, body_bounds(), initial_reserve)
        except RouteBlocked as exc:
            raise RouteBlocked(f"RUN 后重新检查未通过，未发送运动目标。{exc}") from exc
        if reserve < initial_reserve:
            print(f"RUN 后复查通过；横偏停车阈值从 {initial_reserve*100:.0f} cm 收紧到 "
                  f"{reserve*100:.0f} cm，沿原直线执行。", flush=True)
        odom_heading = odom[2] + heading - map_start[2]
        _, starting_side = along_and_side(*map_start[:2], sx, sy, heading)
        if args.diagnose:
            baseline = map_odom_sample()
            trace_start = {"route_start": (sx, sy), "heading_rad": heading, "distance_m": distance,
                           "limit_m": reserve, "map_pose": map_start, "odom_pose": odom,
                           "map_odom": baseline, "amcl": latest_amcl}
        stamp = node.get_clock().now().to_msg()
        goal = FollowPath.Goal(controller_id=name)
        goal.path.header.frame_id, goal.path.header.stamp = "map", stamp
        for x, y, a in path:
            p = PoseStamped()
            p.header = goal.path.header
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
            goal.path.poses.append(p)
        driving = True
        send = follow.send_goal_async(goal)
        handle = wait(send)
        if not handle.accepted:
            raise RuntimeError("控制器未接单。")
        result = handle.get_result_async()
        t0 = last_forward = last_log = time.monotonic()
        while not result.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - t0 > 60 or scan_gate.stale(now) or bad_cmd:
                raise RuntimeError(bad_cmd or "试跑超时或雷达断流。")
            if cmd[0] > 0.005 and now - cmd[2] < 0.5:
                last_forward = cmd[2]
            if now - last_forward > 3:
                raise RuntimeError("连续 3 秒没有收到前进指令。")
            (x, y, a), map_stamp = pose_sample("map")
            (ox, oy, oa), odom_stamp = pose_sample("odom")
            along, side = along_and_side(x, y, sx, sy, heading)
            _, oside = along_and_side(ox, oy, *odom[:2], odom_heading)
            odom_side = starting_side + oside
            map_yaw_error = math.degrees(angle_error(a, heading))
            odom_yaw_error = math.degrees(angle_error(oa, odom_heading))
            detail = (f"地图横偏 {side*100:+.1f} cm / 里程计 {odom_side*100:+.1f} cm；"
                      f"航向误差 地图 {map_yaw_error:.1f}° / 里程计 {odom_yaw_error:.1f}°")
            if args.diagnose:
                trace.append({"elapsed_s": now - t0, "map_pose": (x, y, a), "odom_pose": (ox, oy, oa),
                              "map_stamp_ns": map_stamp, "odom_stamp_ns": odom_stamp,
                              "map_side_m": side, "odom_side_m": odom_side,
                              "map_odom": map_odom_sample(), "amcl": latest_amcl,
                              "cmd_vel": (cmd[0], cmd[1]),
                              "cmd_age_s": now - cmd[2] if math.isfinite(cmd[2]) else None})
            if abs(side) > reserve or abs(odom_side) > reserve:
                raise RuntimeError(f"横偏超过 {reserve*100:.0f} cm：{detail}。")
            if max(map_yaw_error, odom_yaw_error) > math.degrees(STRAIGHT_YAW_LIMIT):
                raise RuntimeError(f"航向超过 {math.degrees(STRAIGHT_YAW_LIMIT):.0f}°：{detail}。")
            odom_travel_limit = distance + STRAIGHT_END_RESERVE if args.diagnose else 4.0
            if (not -STRAIGHT_END_RESERVE <= along <= distance + STRAIGHT_END_RESERVE
                    or math.dist((ox, oy), odom[:2]) > odom_travel_limit):
                raise RuntimeError(f"估计超出试跑范围：前进 {along:.2f} m；{detail}。")
            if now - last_log >= 1:
                print(f"前进 {along:.2f} m；{detail}", flush=True)
                last_log = now
        status = result.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"FollowPath 未成功（状态码 {status}），不自动重试。")
        x, y, _ = pose("map")
        outcome = "FollowPath: SUCCEEDED"
        print(f"FollowPath: SUCCEEDED；地图估计距本次直线目标 {math.dist((x, y), target):.2f} m，请现场确认。")
        return 0
    except (KeyboardInterrupt, EOFError, OSError, ValueError, KeyError, RuntimeError, TransformException) as exc:
        outcome = f"停止：{exc or '手动中断'}"
        print(outcome, flush=True)
        return 1
    finally:
        try:
            if send is not None and handle is None:
                handle = wait(send, 1.5)
            if handle is not None and handle.accepted and (result is None or not result.done()):
                wait(handle.cancel_goal_async(), 2.0)
                state = wait(result if result is not None else handle.get_result_async(), 2.0).status
                print(f"取消后控制器状态码 {state}，请确认车已停稳。", flush=True)
        except Exception:
            print("无法确认取消，请立即使用现场停机手段。", flush=True)
        finally:
            if args.diagnose and trace_start:
                try:
                    save_diagnosis()
                except OSError as exc:
                    print(f"无法保存定位诊断：{exc}", flush=True)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
