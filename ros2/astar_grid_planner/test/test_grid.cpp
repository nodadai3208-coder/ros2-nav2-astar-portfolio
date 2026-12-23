#include "astar_grid_planner/grid.hpp"

#include <cmath>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <queue>
#include <random>
#include <stdexcept>
#include <vector>

using astar_grid_planner::Cell;
using astar_grid_planner::Grid;
using astar_grid_planner::Status;

void require(bool condition, const char * description)
{
  if (!condition) {throw std::runtime_error(description);}
}

void test_geometry()
{
  const Grid g(4, 3, 0.5, {10.0, -5.0}, std::acos(-1.0) / 2, std::vector<std::int8_t>(12));
  const auto p = g.cell_center({2, 1});
  require(std::abs(p.x - 9.25) < 1e-12 && std::abs(p.y + 3.75) < 1e-12, "rotated origin");
  for (int y = 0; y < 3; ++y) {
    for (int x = 0; x < 4; ++x) {
      require(g.world_to_cell(g.cell_center({x, y})) == Cell{x, y}, "cell/world round trip");
    }
  }
  require(!g.world_to_cell({10.01, -4.25}), "negative grid coordinate must be rejected");
  require(!g.world_to_cell({9.0, -2.0}), "positive out-of-bounds coordinate must be rejected");
  require(!g.world_to_cell({std::numeric_limits<double>::quiet_NaN(), 0.0}), "NaN coordinate");
  bool rejected = false;
  try {
    const Grid bad(2, 2, 0.05, {0.0, 0.0}, 0.0, {0, 0, 0});
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  require(rejected, "malformed occupancy grid must be rejected");
}

void test_blocking_and_clearance()
{
  const Grid one(3, 1, 1.0, {0.0, 0.0}, 0.0, {0, -1, 0});
  require(one.search({0, 0}, {2, 0}, 0.0, 100).status == Status::no_path, "unknown blocks passage");
  require(one.search({1, 0}, {0, 0}, 0.0, 100).status == Status::start_blocked, "unknown start");
  require(one.search({0, 0}, {1, 0}, 0.0, 100).status == Status::goal_blocked, "unknown goal");
  const auto same = one.search({0, 0}, {0, 0}, 0.0, 1);
  require(same.status == Status::success && same.cells.size() == 1, "start already in goal cell");

  const Grid band(3, 1, 1.0, {0.0, 0.0}, 0.0, {0, 20, 0});
  require(band.search({0, 0}, {2, 0}, 0.0, 1).status == Status::no_path, "default blocks nonzero");
  require(band.search({0, 0}, {2, 0}, 0.0, 21).status == Status::success, "threshold applied");

  std::vector<std::int8_t> cells(25, 0);
  cells[2 * 5 + 2] = 100;
  const Grid g(5, 5, static_cast<double>(0.05F), {0.0, 0.0}, 0.0, cells);
  require(g.search({1, 2}, {3, 2}, 0.0, 1).cells.size() == 5, "detour around one obstacle");
  require(g.search({1, 1}, {2, 1}, 0.05, 1).status == Status::goal_blocked, "clearance applied");
  require(g.search({1, 1}, {1, 3}, 0.05, 1).status == Status::no_path, "clearance closes passage");
  require(g.search({0, 0}, {3, 3}, 0.05, 1).status == Status::start_blocked, "edge clearance");
  require(g.search({-1, 0}, {3, 3}, 0.0, 1).status == Status::start_blocked, "invalid start cell");
  require(g.search({1, 1}, {5, 0}, 0.0, 1).status == Status::goal_blocked, "invalid goal cell");
}

// Compare against an independent shortest-path baseline on repeatable obstacle layouts.
void test_against_bfs()
{
  constexpr int width = 9;
  constexpr int height = 8;
  constexpr int count = width * height;
  std::mt19937 rng(2026);
  for (int trial = 0; trial < 200; ++trial) {
    std::vector<std::int8_t> cells(count);
    for (auto & v : cells) {v = rng() % 4 == 0 ? 100 : 0;}
    cells.front() = cells.back() = 0;
    const Grid grid(width, height, 1.0, {0.0, 0.0}, 0.0, cells);
    const auto result = grid.search({0, 0}, {width - 1, height - 1}, 0.0, 1);
    std::vector<int> distance(count, -1);
    std::queue<int> queue;
    queue.push(0);
    distance[0] = 0;
    while (!queue.empty()) {
      const auto i = queue.front();
      queue.pop();
      for (int j = 0; j < count; ++j) {
        const int separation = std::abs(j % width - i % width) + std::abs(j / width - i / width);
        if (separation == 1 && cells[j] == 0 && distance[j] < 0) {
          distance[j] = distance[i] + 1;
          queue.push(j);
        }
      }
    }
    if (distance.back() < 0) {
      require(result.status == Status::no_path, "BFS and A* agree when no path exists");
      continue;
    }
    require(result.status == Status::success, "BFS and A* agree when a path exists");
    require(result.cells.size() == static_cast<std::size_t>(distance.back() + 1), "A* is optimal");
    require(result.cells.front() == Cell{0, 0}, "path starts at robot cell");
    require(result.cells.back() == Cell{width - 1, height - 1}, "path ends at goal cell");
    for (std::size_t i = 0; i < result.cells.size(); ++i) {
      const auto p = result.cells[i];
      require(p.x >= 0 && p.x < width && p.y >= 0 && p.y < height, "path stays within grid");
      require(cells[p.y * width + p.x] == 0, "path stays clear of obstacles");
      if (i > 0) {
        const auto q = result.cells[i - 1];
        require(std::abs(p.x - q.x) + std::abs(p.y - q.y) == 1, "path uses four neighbors");
      }
    }
  }
}

int main()
{
  try {
    test_geometry();
    test_blocking_and_clearance();
    test_against_bfs();
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  std::cout << "Grid geometry, occupancy and clearance checks, and 200 BFS comparisons passed.\n";
  return 0;
}
