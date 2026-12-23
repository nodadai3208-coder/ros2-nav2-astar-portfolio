#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace astar_grid_planner
{
struct Point
{
  double x;
  double y;
};

struct Cell
{
  int x;
  int y;

  bool operator==(const Cell & other) const { return x == other.x && y == other.y; }
};

enum class Status { success, start_blocked, goal_blocked, no_path };

struct Plan
{
  Status status;
  std::vector<Cell> cells;
  std::size_t expanded = 0;
};

class Grid
{
public:
  Grid(int width, int height, double resolution, Point origin, double origin_yaw,
    std::vector<std::int8_t> occupancy);

  std::optional<Cell> world_to_cell(Point point) const;
  Point cell_center(Cell cell) const;
  double resolution() const { return resolution_; }

  // Unknown cells and space beyond the map are blocked. Clearance is a disk of cell centers.
  Plan search(Cell start, Cell goal, double clearance_m, int occupied_threshold) const;

private:
  bool contains(Cell cell) const;
  std::size_t index(Cell cell) const;
  Cell cell_at(std::size_t index) const;

  int width_;
  int height_;
  double resolution_;
  Point origin_;
  double cos_yaw_;
  double sin_yaw_;
  std::vector<std::int8_t> occupancy_;
};
}  // namespace astar_grid_planner
