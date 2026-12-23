from heapq import heappop, heappush
from math import floor
from pathlib import Path

import yaml
from PIL import Image, ImageDraw

map_file = Path(__file__).resolve().parent / "maps" / "indoor_map_v2.yaml"
cfg = yaml.safe_load(map_file.read_text())
image = Image.open(map_file.parent / cfg["image"]).convert("L")
width, height = image.size
pixels = image.load()
resolution = cfg["resolution"]
ox, oy, yaw = cfg["origin"]

if yaw != 0:
    raise SystemExit("这个入门版只处理原点没有旋转的地图。")


def to_cell(x, y):
    return floor((x - ox) / resolution), floor((y - oy) / resolution)


def raw_free(cell):
    col, row = cell
    if 73 <= col <= 77 and 35 <= row <= 41:
        return False
    if not (0 <= col < width and 0 <= row < height):
        return False
    gray = pixels[col, height - 1 - row]
    occupancy = 1 - gray / 255 if cfg["negate"] == 0 else gray / 255
    return occupancy < cfg["free_thresh"]  # 墙和未知区域都不走

# 地图每格 0.05 米，5 格约 0.25 米。
# 不只检查车中心那一格，还检查它周围的一圈。
def is_free(cell):
    x, y = cell
    for dx in range(-5, 6):
        for dy in range(-5, 6):
            if dx * dx + dy * dy <= 25:
                if not raw_free((x + dx, y + dy)):
                    return False
    return True
def search(start, goal, use_heuristic):
    def h(cell):
        if not use_heuristic:
            return 0
        return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

    queue = [(h(start), 0, start)]
    best = {start: 0}
    expanded = 0

    while queue:
        _, g, current = heappop(queue)
        if g != best[current]:
            continue
        if current == goal:
            return g, expanded

        expanded += 1
        x, y = current
        for nxt in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]:
            new_g = g + 1
            if is_free(nxt) and new_g < best.get(nxt, float("inf")):
                best[nxt] = new_g
                heappush(queue, (new_g + h(nxt), new_g, nxt))

    return None, expanded


start = to_cell(1.8214, -0.1311)
goal = to_cell(3.8237, -0.1342)
if not is_free(start) or not is_free(goal):
    raise SystemExit("起点或终点不在可通行区域。")

for name, use_h in [("Dijkstra", False), ("A*", True)]:
    steps, expanded = search(start, goal, use_h)
    if steps is None:
        print(f"{name}: 无路，展开 {expanded} 个格子")
    else:
        print(f"{name}: {steps} 步，{steps * resolution:.2f} 米，"
              f"展开 {expanded} 个格子")
