#include "astar_grid_planner/grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace astar_grid_planner
{
Grid::Grid(int width, int height, double resolution, Point origin, double origin_yaw,
  std::vector<std::int8_t> occupancy)
: width_(width), height_(height), resolution_(resolution), origin_(origin),
  cos_yaw_(std::cos(origin_yaw)), sin_yaw_(std::sin(origin_yaw)), occupancy_(std::move(occupancy))
{
  if (width_ <= 0 || height_ <= 0 || !std::isfinite(resolution_) || resolution_ <= 0.0 ||
    !std::isfinite(origin_.x) || !std::isfinite(origin_.y) || !std::isfinite(origin_yaw))
  {
    throw std::invalid_argument("invalid map geometry");
  }
  const auto w = static_cast<std::size_t>(width_);
  const auto h = static_cast<std::size_t>(height_);
  if (h > std::numeric_limits<std::size_t>::max() / w || occupancy_.size() != w * h) {
    throw std::invalid_argument("occupancy data size does not match map dimensions");
  }
}

bool Grid::contains(Cell cell) const
{
  return cell.x >= 0 && cell.y >= 0 && cell.x < width_ && cell.y < height_;
}

std::size_t Grid::index(Cell cell) const
{
  return static_cast<std::size_t>(cell.y) * width_ + cell.x;
}

Cell Grid::cell_at(std::size_t i) const
{
  return {static_cast<int>(i % width_), static_cast<int>(i / width_)};
}

std::optional<Cell> Grid::world_to_cell(Point point) const
{
  const double dx = point.x - origin_.x;
  const double dy = point.y - origin_.y;
  const double x = (cos_yaw_ * dx + sin_yaw_ * dy) / resolution_;
  const double y = (-sin_yaw_ * dx + cos_yaw_ * dy) / resolution_;
  if (!(x >= 0.0 && y >= 0.0 && x < width_ && y < height_)) {
    return std::nullopt;
  }
  // Both coordinates are nonnegative, so truncation is equivalent to floor.
  return Cell{static_cast<int>(x), static_cast<int>(y)};
}

Point Grid::cell_center(Cell cell) const
{
  const double x = (cell.x + 0.5) * resolution_;
  const double y = (cell.y + 0.5) * resolution_;
  return {origin_.x + cos_yaw_ * x - sin_yaw_ * y, origin_.y + sin_yaw_ * x + cos_yaw_ * y};
}

Plan Grid::search(Cell start, Cell goal, double clearance_m, int occupied_threshold) const
{
  if (!std::isfinite(clearance_m) || clearance_m < 0.0 ||
    occupied_threshold < 1 || occupied_threshold > 100)
  {
    throw std::invalid_argument("invalid clearance or occupancy threshold");
  }

  // The small tolerance avoids losing a whole cell at a float32 map resolution boundary.
  const double radius = clearance_m / resolution_ + 1e-6;
  const double extent_f = std::floor(radius);
  if (!contains(start) || extent_f > (std::min(width_, height_) - 1) / 2) {
    return {Status::start_blocked, {}};
  }
  if (!contains(goal)) {
    return {Status::goal_blocked, {}};
  }
  const int extent = static_cast<int>(extent_f);
  const auto n = occupancy_.size();
  std::vector<int> half_widths;
  for (int dy = -extent; dy <= extent; ++dy) {
    half_widths.push_back(static_cast<int>(std::sqrt(radius * radius - double(dy) * dy)));
  }

  std::vector<std::int8_t> free_cache(n, -1);
  const auto traversable = [&](Cell cell) {
      const auto i = index(cell);
      auto & cached = free_cache[i];
      if (cached != -1) {return cached == 1;}
      if (cell.x < extent || cell.y < extent ||
        width_ - 1 - cell.x < extent || height_ - 1 - cell.y < extent)
      {
        cached = 0;
        return false;
      }
      for (int dy = -extent; dy <= extent; ++dy) {
        const int dx = half_widths[dy + extent];
        auto offset = index({cell.x - dx, cell.y + dy});
        for (int col = -dx; col <= dx; ++col, ++offset) {
          const auto value = occupancy_[offset];
          if (value < 0 || value >= occupied_threshold) {
            cached = 0;
            return false;
          }
        }
      }
      cached = 1;
      return true;
    };

  if (!traversable(start)) {return {Status::start_blocked, {}};}
  if (!traversable(goal)) {return {Status::goal_blocked, {}};}

  using Cost = std::uint64_t;
  struct Entry {Cost f; Cost g; std::size_t i;};
  const auto lower_priority = [](const Entry & a, const Entry & b) {
      if (a.f != b.f) {return a.f > b.f;}
      if (a.g != b.g) {return a.g < b.g;}
      return a.i > b.i;
    };
  const auto heuristic = [goal](Cell cell) {
      return static_cast<Cost>(std::abs(goal.x - cell.x)) + std::abs(goal.y - cell.y);
    };
  constexpr std::array<Cell, 4> offsets{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
  std::priority_queue<Entry, std::vector<Entry>, decltype(lower_priority)> open(lower_priority);
  std::vector<Cost> best(n, std::numeric_limits<Cost>::max());
  std::vector<std::size_t> parent(n, n);
  const auto start_index = index(start);
  const auto goal_index = index(goal);
  best[start_index] = 0;
  open.push({heuristic(start), 0, start_index});

  std::size_t expanded = 0;
  while (!open.empty()) {
    const auto current = open.top();
    open.pop();
    if (current.g != best[current.i]) {continue;}
    ++expanded;
    if (current.i == goal_index) {
      std::vector<Cell> cells;
      for (auto i = goal_index; i != n; i = parent[i]) {
        cells.push_back(cell_at(i));
      }
      std::reverse(cells.begin(), cells.end());
      return {Status::success, std::move(cells), expanded};
    }
    const auto cell = cell_at(current.i);
    for (const auto offset : offsets) {
      const Cell next{cell.x + offset.x, cell.y + offset.y};
      if (!contains(next)) {continue;}
      const auto i = index(next);
      const auto g = current.g + 1;
      if (g < best[i] && traversable(next)) {
        best[i] = g;
        parent[i] = current.i;
        open.push({g + heuristic(next), g, i});
      }
    }
  }
  return {Status::no_path, {}, expanded};
}
}  // namespace astar_grid_planner
