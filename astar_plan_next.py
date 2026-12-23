import argparse
from heapq import heappop, heappush
from math import floor
from pathlib import Path

import yaml
from PIL import Image, ImageDraw

project_dir = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description="在保存的 JetAcker 实车地图上离线运行 A*。")
parser.add_argument("--output-dir", type=Path, help="新的输出目录；相对路径以脚本目录为基准。")
parser.add_argument("--start", type=float, nargs=2, metavar=("X", "Y"), default=(-0.008, 0.015))
args = parser.parse_args()
map_file = project_dir.parent / "JetAcker地图" / "ground_19700101_083118.yaml"
if not map_file.is_file():
    map_file = Path.home() / "jetacker_maps" / "ground_19700101_083118.yaml"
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
def astar(start, goal):
    def h(cell):
        return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

    queue = [(h(start), 0, start)]
    best = {start: 0}
    parent = {}

    while queue:
        _, g, current = heappop(queue)
        if g != best[current]:
            continue

        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return path[::-1]

        x, y = current
        for nxt in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]:
            new_g = g + 1
            if is_free(nxt) and new_g < best.get(nxt, float("inf")):
                best[nxt] = new_g
                parent[nxt] = current
                heappush(queue, (new_g + h(nxt), new_g, nxt))

    return None

start = to_cell(*args.start)
goal = to_cell(-3.77015, -0.04457)
print(f"起点格子：{start}，终点格子：{goal}")

if not is_free(start) or not is_free(goal):
    raise SystemExit("起点或终点不在空地，请先检查坐标。")

path = astar(start, goal)
if path is None:
    raise SystemExit("没有找到可通行路线。")

scale = 5
preview = image.convert("RGB").resize(
    (width * scale, height * scale), getattr(Image, "Resampling", Image).NEAREST
)
draw = ImageDraw.Draw(preview)
points = [(x * scale + 2, (height - 1 - y) * scale + 2) for x, y in path]
draw.line(points, fill="blue", width=3)
for (px, py), color in [(points[0], "green"), (points[-1], "red")]:
    draw.ellipse((px - 5, py - 5, px + 5, py + 5), fill=color)
runs_dir = project_dir / (args.output_dir or "runs_long_real")
if args.output_dir is not None and runs_dir.exists():
    raise SystemExit(f"输出目录已存在，请选新目录：{runs_dir}")
runs_dir.mkdir(parents=True, exist_ok=args.output_dir is None)
preview.save(runs_dir / "astar_route.png")
with (runs_dir / "astar_path.csv").open("w", encoding="utf-8") as f:
    f.write("x,y\n")
    for col, row in path:
        x = ox + (col + 0.5) * resolution
        y = oy + (row + 0.5) * resolution
        f.write(f"{x:.4f},{y:.4f}\n")
print(f"找到路线：{len(path) - 1} 步，约 {(len(path) - 1) * resolution:.2f} 米")
print(f"已保存到 {runs_dir}：绿点是起点，红点是终点，蓝线是路线")



