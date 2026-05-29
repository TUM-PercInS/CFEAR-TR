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
#include "cfear_radarodometry/voxel_hash_map.h"

#include <Eigen/Core>
#include <algorithm>
#include <tuple>
#include <utility>
#include <vector>
#include <pcl/common/distances.h>

namespace {
using CFEAR_Radarodometry::Voxel;
static const std::array<Voxel, 9> voxel_shifts{
    {Voxel{0, 0},   Voxel{1, 0},   Voxel{-1, 0}, Voxel{0, 1},   Voxel{0, -1},
    Voxel{1, 1},   Voxel{1, -1},  Voxel{-1, 1},  Voxel{-1, -1}}};
}  // namespace

namespace CFEAR_Radarodometry {

std::tuple<pcl::PointXY, int, double> VoxelHashMap::GetClosestNeighbor(
    const pcl::PointXY &query) const {
    // Convert the point to voxel coordinates
    const auto &voxel = PointToVoxel(query, voxel_size_);
    // Find the nearest neighbor
    std::pair<int, pcl::PointXY> closest_neighbor = {-1, pcl::PointXY()};
    double closest_distance = std::numeric_limits<double>::max();
    int closest_index = -1;
    std::for_each(voxel_shifts.cbegin(), voxel_shifts.cend(), [&](const auto &voxel_shift) {
        const auto &query_voxel = voxel + voxel_shift;
        auto search = map_.find(query_voxel);
        if (search != map_.end()) {
            const auto &points = search.value();
            const std::pair<int, pcl::PointXY> &neighbor = *std::min_element(
                points.indexed_points.cbegin(), points.indexed_points.cend(), [&](const auto &lhs, const auto &rhs) {
                    return pcl::euclideanDistance(lhs.second, query) < pcl::euclideanDistance(rhs.second, query);
                });
            double distance = pcl::euclideanDistance(neighbor.second, query);
            if (distance < closest_distance) {
                closest_neighbor = neighbor;
                closest_distance = distance;
                closest_index = neighbor.first;
            }
        }
    });
    return std::make_tuple(closest_neighbor.second, closest_index, closest_distance);
}

pcl::PointCloud<pcl::PointXYZ> VoxelHashMap::Pointcloud() const {
    std::vector<std::pair<int, pcl::PointXY>> unsorted_points;
    unsorted_points.reserve(map_.size() * static_cast<size_t>(max_points_per_voxel_));
    std::for_each(map_.cbegin(), map_.cend(), [&](const auto &map_element) {
        const auto &[voxel, voxel_block] = map_element;
        (void)voxel;
        for (const auto &point : voxel_block.indexed_points) {
            unsorted_points.push_back(point);
        }
    });
    pcl::PointCloud<pcl::PointXYZ> points(unsorted_points.size(), 1);
    std::for_each(unsorted_points.cbegin(), unsorted_points.cend(), [&](const auto &point) {
        points.points.at(point.first) = pcl::PointXYZ(point.second.x, point.second.y, static_cast<double>(point.first));
    });
    points.points.shrink_to_fit();
    return points;
}

void VoxelHashMap::AddPoints(const pcl::PointCloud<pcl::PointXY>::Ptr &points) {
    for (int i = 0; i < points->size(); ++i) {
        const auto &point = points->points[i];
        auto voxel = PointToVoxel(point, voxel_size_);
        auto search = map_.find(voxel);
        if (search != map_.end()) {
            auto &voxel_block = search.value();
            voxel_block.AddPoint({i, point});
        } else {
            std::vector<std::pair<int, pcl::PointXY>> initial_cloud;
            initial_cloud.push_back({i, point});
            map_.insert({voxel, VoxelBlock{initial_cloud, max_points_per_voxel_}});
        }
    }
}
}  // namespace CFEAR_Radarodometry