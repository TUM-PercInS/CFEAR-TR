// MIT License
//
// Copyright (c) 2022 Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Cyrill
// Stachniss.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// NOTE: This implementation is heavily inspired in the original CT-ICP VoxelHashMap implementation,
// although it was heavily modifed and drastically simplified, but if you are using this module you
// should at least acknoowledge the work from CT-ICP by giving a star on GitHub
#pragma once

#include <tsl/robin_map.h>

#include <Eigen/Core>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>

namespace CFEAR_Radarodometry {

using Voxel = Eigen::Vector2i;

template <typename PointType>
inline Voxel PointToVoxel(const PointType &point, const double voxel_size) {
    return Voxel(static_cast<int>(std::floor(point.x / voxel_size)),
                    static_cast<int>(std::floor(point.y / voxel_size)));
}

struct VoxelHash {
    size_t operator()(const Voxel &voxel) const {
        const uint32_t *vec = reinterpret_cast<const uint32_t *>(voxel.data());
        return (vec[0] * 73856093 ^ vec[1] * 19349669);
    }
};

struct VoxelHashMap {
    struct VoxelBlock {
        // buffer of points with a max limit of n_points
        std::vector<std::pair<int, pcl::PointXY>> indexed_points;
        int num_points_;
        inline void AddPoint(const std::pair<int, pcl::PointXY> &indexed_point) {
            if (indexed_points.size() < static_cast<size_t>(num_points_)) indexed_points.push_back(indexed_point);
        }
    };

    explicit VoxelHashMap(double voxel_size, double max_distance, int max_points_per_voxel)
        : voxel_size_(voxel_size),
          max_distance_(max_distance),
          max_points_per_voxel_(max_points_per_voxel) {}

    VoxelHashMap() = default;

    inline void Clear() { map_.clear(); }
    inline bool Empty() const { return map_.empty(); }
    std::tuple<pcl::PointXY, int, double> GetClosestNeighbor(const pcl::PointXY &query) const;
    void AddPoints(const pcl::PointCloud<pcl::PointXY>::Ptr &points);
    pcl::PointCloud<pcl::PointXYZ> Pointcloud() const;

    double voxel_size_ = 3.0;
    double max_distance_ = 10000.0;
    int max_points_per_voxel_ = 100;
    tsl::robin_map<Voxel, VoxelBlock, VoxelHash> map_;
};
}  // namespace CFEAR_Radarodometry