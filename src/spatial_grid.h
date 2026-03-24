#pragma once
#include "rigidbody.h"
#include <vector>

class SpatialGrid {
public:
    SpatialGrid(int cell_size, int world_w, int world_h);

    void clear();
    void insert(int id, const AABB& aabb);
    void getPotentialPairs(std::vector<std::pair<int,int>>& pairs) const;

    int cellSize() const { return cell_size_; }
    int cols()     const { return cols_; }
    int rows()     const { return rows_; }
    const std::vector<int>& cell(int c, int r) const { return cells_[r * cols_ + c]; }

private:
    int cell_size_, cols_, rows_;
    std::vector<std::vector<int>> cells_;
};
