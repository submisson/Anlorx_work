// Copyright 2020 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/*
 *  Copyright (c) 2018, Nagoya University
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *  * Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 *  * Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 *  * Neither the name of Autoware nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *  DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 *  FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 *  SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 *  OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ********************/

#include "autoware/costmap_generator/utils/points_to_costmap.hpp"

#include <cmath>
#include <string>

namespace autoware::costmap_generator
{

grid_map::Matrix PointsToCostmap::makeCostmapFromPoints(
  const double maximum_height_thres, const double minimum_lidar_height_thres,
  const double grid_min_value, const double grid_max_value, const grid_map::GridMap & gridmap,
  const std::string & gridmap_layer_name, const pcl::PointCloud<pcl::PointXYZ> & in_sensor_points)
{
  // Start a clean layer even when every point in a previously occupied cell is filtered out.
  const auto & layer = gridmap[gridmap_layer_name];
  grid_map::Matrix costs = grid_map::Matrix::Constant(layer.rows(), layer.cols(), grid_min_value);
  const double resolution = gridmap.getResolution();
  const double x0 = gridmap.getLength().x() / 2.0 + gridmap.getPosition().x();
  const double y0 = gridmap.getLength().y() / 2.0 + gridmap.getPosition().y();
  for (const auto & point : in_sensor_points) {
    if (
      !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
      point.z > maximum_height_thres || point.z < minimum_lidar_height_thres) {
      continue;
    }
    // Preserve our existing cell convention. Use the actual grid dimensions after rounding.
    const double x = std::ceil((x0 - point.x) / resolution);
    const double y = std::ceil((y0 - point.y) / resolution);
    if (x >= 0 && x < layer.rows() && y >= 0 && y < layer.cols()) {
      costs(static_cast<int>(x), static_cast<int>(y)) = grid_max_value;
    }
  }
  return costs;
}

}  // namespace autoware::costmap_generator
