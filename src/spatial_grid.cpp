#include "spatial_grid.h"
#include <algorithm>
#include <set>

SpatialGrid::SpatialGrid(int cell_size, int world_w, int world_h)
    : cell_size_(cell_size),
      cols_((world_w + cell_size - 1) / cell_size),
      rows_((world_h + cell_size - 1) / cell_size),
      cells_(cols_ * rows_) {}

void SpatialGrid::clear() {
    for (auto& c : cells_) c.clear();
}

void SpatialGrid::insert(int id, const AABB& aabb) {
    int x0 = std::max(0, static_cast<int>(aabb.min.x) / cell_size_);
    int y0 = std::max(0, static_cast<int>(aabb.min.y) / cell_size_);
    int x1 = std::min(cols_ - 1, static_cast<int>(aabb.max.x) / cell_size_);
    int y1 = std::min(rows_ - 1, static_cast<int>(aabb.max.y) / cell_size_);

    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x)
            cells_[y * cols_ + x].push_back(id);
}

void SpatialGrid::getPotentialPairs(std::vector<std::pair<int,int>>& pairs) const {
    std::set<std::pair<int,int>> seen;
    for (auto& cell : cells_) {
        for (size_t i = 0; i < cell.size(); ++i) {
            for (size_t j = i + 1; j < cell.size(); ++j) {
                int a = std::min(cell[i], cell[j]);
                int b = std::max(cell[i], cell[j]);
                if (seen.insert({a, b}).second)
                    pairs.push_back({a, b});
            }
        }
    }
}
