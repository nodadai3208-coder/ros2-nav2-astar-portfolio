#!/usr/bin/env python3
"""Read-only diagnosis of the selected JetAcker corridor; never sends a goal."""

import math
import sys
import time

START = (-0.008, 0.015)
GOAL = (-3.77015, -0.04457)
TEST_GOAL = (-3.77015, -0.10)


class Grid:
    def __init__(self, header, origin, resolution, width, height, data):
        if header.frame_id != "map" or not resolution > 0 or len(data) != width * height:
            raise RuntimeError("未取得有效的 map 栅格。")
        q = origin.orientation
        a = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.x, self.y = origin.position.x, origin.position.y
        self.c, self.s, self.r = math.cos(a), math.sin(a), resolution
        self.width, self.height, self.data = width, height, data

    def cell(self, x, y):
        x, y = x - self.x, y - self.y
        return (math.floor((self.c * x + self.s * y) / self.r),
                math.floor((-self.s * x + self.c * y) / self.r))

    def center(self, i, j):
        x, y = (i + 0.5) * self.r, (j + 0.5) * self.r
        return self.x + self.c * x - self.s * y, self.y + self.s * x + self.c * y

    def get(self, i, j):
        if 0 <= i < self.width and 0 <= j < self.height:
            return self.data[j * self.width + i]
        return None

    def at(self, x, y):
        return self.get(*self.cell(x, y))

    def nearest_obstacle(self, x, y, limit=0.8):
        i, j = self.cell(x, y)
        reach = math.ceil(limit / self.r) + 1
        closest = None
        for a in range(max(i - reach, 0), min(i + reach + 1, self.width)):
            for b in range(max(j - reach, 0), min(j + reach + 1, self.height)):
                if self.get(a, b) != 254:
                    continue
                pos = self.center(a, b)
                d = math.dist((x, y), pos)
                if d <= limit and (closest is None or d < closest[0]):
                    closest = (d, pos)
        return closest


def first_block(grid, goal):
    n = math.ceil(math.dist(START, goal) / min(0.005, grid.r / 4))
    for i in range(n + 1):
        t = i / n
        x, y = (a + (b - a) * t for a, b in zip(START, goal))
        value = grid.at(x, y)
        if value is None or value >= 253:
            return x, y, value
    return None


def describe(live, static, goal, title):
    block = first_block(live, goal)
    if block is None:
        print(f"{title}：当前全局代价图未见拦截格（只读检查，不代表准许起跑）。")
        return
    x, y, value = block
    print(f"{title}：首个拦截 ({x:.3f}, {y:.3f})，代价={value}。")
    nearby = live.nearest_obstacle(x, y)
    if nearby is None:
        print("  80 cm 内没找到 254 障碍格；仅凭这一次快照不能判定安全区来源。")
        return
    distance, (sx, sy) = nearby
    v = static.at(sx, sy) if static else None
    label = ("未取得该处静态图" if v is None else "静态图为未知" if v < 0
             else "静态图也标为障碍" if v >= 65 else "静态图未标为障碍")
    print(f"  最近 254 障碍格中心 ({sx:.3f}, {sy:.3f})，离拦截点 {distance*100:.1f} cm；{label}。")


def main():
    import rclpy
    from nav2_msgs.srv import GetCostmap
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile

    rclpy.init()
    node = rclpy.create_node("inspect_straight_blocker")
    try:
        maps = []
        node.create_subscription(OccupancyGrid, "/map", lambda msg: maps.append(msg),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        client = node.create_client(GetCostmap, "/global_costmap/get_costmap")
        if not client.wait_for_service(timeout_sec=4):
            raise RuntimeError("没有找到全局代价地图服务。")
        future = client.call_async(GetCostmap.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=4)
        if not future.done():
            raise RuntimeError("读取实时全局代价地图超时。")
        msg = future.result().map
        m = msg.metadata
        live = Grid(msg.header, m.origin, m.resolution, m.size_x, m.size_y, msg.data)
        until = time.monotonic() + 2
        while not maps and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        static = None
        if maps:
            m, info = maps[-1], maps[-1].info
            static = Grid(m.header, info.origin, info.resolution, info.width, info.height, m.data)
        describe(live, static, GOAL, "你原选的直线")
        describe(live, static, TEST_GOAL, "上次横移 5.5 cm 的直线")
        print("只读检查结束；没发送运动指令，也没改地图或参数。")
        return 0
    except RuntimeError as e:
        print(f"检查停止：{e}")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
