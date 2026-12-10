/*********************************************************************
 *
 * Software License Agreement
 *
 *  Copyright (c) 2018, Simbe Robotics, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Simbe Robotics, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Steve Macenski (steven.macenski@simberobotics.com)
 *********************************************************************/
/*
 * --- BEAR MODIFICATION START ---
 * Portions Copyright (c) 2025-2026, Bear Robotics, Inc.
 * This file was modified by Bear Robotics, Inc. between 2025 and 2026.
 * Description of changes:
 *  - Integration with Bear Robotics internal navigation stack
 *  - Multi-robot obstacle tracking and coordination support
 *  - Robot motion tracking for self-clearing
 *  - Front blind-spot clearing prism for near-range obstacle clearing
 *  - Inter-sensor decay prism that accelerates voxel decay in the
 *    blind-spot region between sensors
 *  - CheckBlindSpot and ClearRobotFootprint services
 *  - Sensor data filtering (noise filter, frustum-based filtering)
 *  - Safety zone frustum support
 *  - Per-voxel-class obstacle policies (per-class decay and clearing)
 *  - Frustums identified per observation source instead of sensor frame
 *  - Hit streak promotion gate (marked generic until promoted)
 *  - Hit streak creation gate (unmarked until created)
 *  - Per-class voxel point cloud topics
 *  - ClearClassVoxels service (removes every voxel of one class)
 *  - Voxel grid wipe on pose reset or map change
 *  - Various bug fixes and performance improvements
 *    (see git history for detailed per-commit changes)
 * Contributors:
 *  - Vincent Benenati (vincent.benenati@bearrobotics.ai)
 *  - Shivani Sivakumar (shivani.sivakumar@bearrobotics.ai)
 *  - Seung-Hun (Hoon) Han (seunghun.han@bearrobotics.ai)
 * --- BEAR MODIFICATION END ---
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 */

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <spatio_temporal_voxel_layer/spatio_temporal_voxel_grid.hpp>
#include <unordered_map>
#include <vector>

namespace volume_grid {

namespace {

constexpr std::array<std::array<float, 3>, 6> kSourceColors = {{
    {0.0f, 0.0f, 1.0f},
    {0.0f, 1.0f, 0.0f},
    {1.0f, 0.0f, 0.0f},
    {1.0f, 0.0f, 1.0f},
    {1.0f, 1.0f, 0.0f},
    {0.0f, 1.0f, 1.0f},
}};
constexpr float kSourceColorAlpha = 0.5f;

// Keeps the batch's source order and puts each source's clouds oldest first.
std::vector<const observation::MeasurementReading*>
GetReadingsOldestFirstPerSource(
    const std::vector<observation::MeasurementReading>& readings) {
  std::unordered_map<std::size_t, std::size_t> source_rank_by_index;
  for (const observation::MeasurementReading& reading : readings) {
    source_rank_by_index.try_emplace(reading._source_index,
                                     source_rank_by_index.size());
  }
  std::vector<const observation::MeasurementReading*> ordered_readings;
  ordered_readings.reserve(readings.size());
  for (const observation::MeasurementReading& reading : readings) {
    ordered_readings.push_back(&reading);
  }
  std::stable_sort(
      ordered_readings.begin(), ordered_readings.end(),
      [&source_rank_by_index](const observation::MeasurementReading* lhs,
                              const observation::MeasurementReading* rhs) {
        const std::size_t lhs_rank =
            source_rank_by_index.at(lhs->_source_index);
        const std::size_t rhs_rank =
            source_rank_by_index.at(rhs->_source_index);
        if (lhs_rank != rhs_rank) {
          return lhs_rank < rhs_rank;
        }
        return lhs->_observation_sequence_number <
               rhs->_observation_sequence_number;
      });
  return ordered_readings;
}

}  // namespace

/*****************************************************************************/
SpatioTemporalVoxelGrid::SpatioTemporalVoxelGrid(
    const float& voxel_size, const double& background_value,
    const int& decay_model, const double& voxel_decay, const bool& pub_voxels,
    std::unique_ptr<geometry::FootprintFrustum> safety_zone_frustum,
    std::unique_ptr<geometry::InterSensorDecayPrism> inter_sensor_decay_prism,
    std::vector<std::unique_ptr<geometry::FootprintClearingPrism>>
        front_blind_spot_clearing_prisms,
    std::unique_ptr<DynamicObstacleTracker> dynamic_obstacle_tracker,
    std::unique_ptr<RobotMotionTracker> robot_motion_tracker,
    std::optional<VoxelClassTable> class_table)
    : _background_value(background_value),
      _voxel_size(voxel_size),
      _decay_model(decay_model),
      _pub_voxels(pub_voxels),
      _safety_zone_frustum(std::move(safety_zone_frustum)),
      _inter_sensor_decay_prism(std::move(inter_sensor_decay_prism)),
      _front_blind_spot_clearing_prisms(
          std::move(front_blind_spot_clearing_prisms)),
      _dynamic_obstacle_tracker(std::move(dynamic_obstacle_tracker)),
      _robot_motion_tracker(std::move(robot_motion_tracker)),
      _class_table(class_table
                       ? std::move(*class_table)
                       : VoxelClassTable::CreateGenericOnly(voxel_decay)),
      _grid_points(new std::vector<geometry_msgs::Point32>),
      _cost_map(new std::unordered_map<occupany_cell, uint>),
      _nh()
/*****************************************************************************/
{
  this->InitializeGrid();
}

/*****************************************************************************/
SpatioTemporalVoxelGrid::~SpatioTemporalVoxelGrid(void)
/*****************************************************************************/
{
  // pcl pointclouds free themselves
  if (_cost_map) {
    delete _cost_map;
  }

  if (_grid_points) {
    delete _grid_points;
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::InitializeGrid(void)
/*****************************************************************************/
{
  // initialize the OpenVDB Grid volume
  openvdb::initialize();

  // make it default to background value
  _grid = openvdb::DoubleGrid::create(_background_value);

  // setup scale and tranform
  openvdb::Mat4d m = openvdb::Mat4d::identity();
  m.preScale(openvdb::Vec3d(_voxel_size, _voxel_size, _voxel_size));
  m.preTranslate(openvdb::Vec3d(0, 0, 0));
  m.preRotate(openvdb::math::Z_AXIS, 0);

  // setup transform and other metadata
  _grid->setTransform(openvdb::math::Transform::createLinearTransform(m));
  _grid->setName("SpatioTemporalVoxelLayer");
  _grid->insertMeta("Voxel Size", openvdb::FloatMetadata(_voxel_size));
  _grid->setGridClass(openvdb::GRID_LEVEL_SET);

  // Shares _grid's transform so a voxel maps to the same index in both.
  _class_grid = openvdb::Int32Grid::create(ToClassId(VoxelClass::kGeneric));
  _class_grid->setTransform(_grid->transform().copy());
  _class_grid->setName("SpatioTemporalVoxelClass");

  _frustum_viz_pub = _nh.advertise<visualization_msgs::MarkerArray>(
      "/spatio_temporal_voxel_layer/frustums", 1);
  return;
}

void SpatioTemporalVoxelGrid::SetRobotPose(double x, double y, double yaw) {
  _robot_x = x;
  _robot_y = y;
  _robot_yaw = yaw;
}

void SpatioTemporalVoxelGrid::ClearCircularArea(double center_x,
                                                double center_y,
                                                double radius) {
  boost::unique_lock<boost::mutex> lock(_grid_lock);

  const double radius_sq = radius * radius;
  const bool needs_class_check = !_class_grid->empty();
  openvdb::DoubleGrid::Accessor value_accessor = _grid->getAccessor();
  openvdb::Int32Grid::Accessor class_accessor = _class_grid->getAccessor();
  openvdb::DoubleGrid::ValueOnCIter cit_grid = _grid->cbeginValueOn();
  for (; cit_grid.test(); ++cit_grid) {
    const openvdb::Coord pt_index(cit_grid.getCoord());
    const openvdb::Vec3d pose_world = this->IndexToWorld(pt_index);

    const double dx = pose_world.x() - center_x;
    const double dy = pose_world.y() - center_y;
    const double distance_sq = dx * dx + dy * dy;
    if (distance_sq > radius_sq) {
      continue;
    }

    // Class lookup only for voxels actually inside the circle.
    if (needs_class_check &&
        !_class_table.GetPolicy(ToVoxelClass(class_accessor.getValue(pt_index)))
             .cleared_by_footprint_clear) {
      continue;
    }
    ClearGridPoint(pt_index, value_accessor, class_accessor);
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::ClearFrustums(
    const std::vector<observation::MeasurementReading>& clearing_readings,
    std::unordered_set<occupany_cell>& cleared_cells,
    std::vector<DynamicObstacleReading>& dynamic_obstacle_readings,
    std::vector<RobotMotionReading>& robot_motion_readings,
    std::vector<std::unique_ptr<geometry::IClearingFrustum>>
        extra_dynamic_clearing_frustums)
/*****************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);

  // Keep robot-anchored debug geometry current even when no voxels are active.
  geometry_msgs::Point robot_position;
  robot_position.x = _robot_x;
  robot_position.y = _robot_y;
  robot_position.z = 0.0;
  tf2::Quaternion q;
  // roll=0, pitch=0, yaw=yaw
  q.setRPY(0, 0, _robot_yaw);
  geometry_msgs::Quaternion robot_orientation = tf2::toMsg(q);
  _safety_zone_frustum->SetPosition(robot_position);
  _safety_zone_frustum->SetOrientation(robot_orientation);
  _safety_zone_frustum->TransformModel();
  _safety_zone_frustum->PublishVisualization();
  if (_inter_sensor_decay_prism) {
    _inter_sensor_decay_prism->SetPosition(robot_position);
    _inter_sensor_decay_prism->SetOrientation(robot_orientation);
    _inter_sensor_decay_prism->TransformModel();
    _inter_sensor_decay_prism->PublishVisualization();
  }
  for (const std::unique_ptr<geometry::FootprintClearingPrism>& prism :
       _front_blind_spot_clearing_prisms) {
    prism->SetPosition(robot_position);
    prism->SetOrientation(robot_orientation);
    prism->TransformModel();
    prism->PublishVisualization();
  }

  _grid_points->clear();
  for (std::vector<geometry_msgs::Point32>& points : _class_points) {
    points.clear();
  }
  _cost_map->clear();
  _class_map.clear();

  if (this->IsGridEmpty()) {
    return;
  }

  std::vector<frustum_model> obs_frustums;
  std::vector<std::unique_ptr<geometry::IClearingFrustum>>
      dynamic_obstacle_frustums;
  dynamic_obstacle_frustums =
      _dynamic_obstacle_tracker->GenerateDynamicObstacleClearingFrustums(
          dynamic_obstacle_readings);
  auto robot_motion_frustums =
      _robot_motion_tracker->GenerateRobotMotionClearingFrustums(
          robot_motion_readings, ros::Time::now());
  dynamic_obstacle_frustums.insert(
      dynamic_obstacle_frustums.end(),
      std::make_move_iterator(robot_motion_frustums.begin()),
      std::make_move_iterator(robot_motion_frustums.end()));
  dynamic_obstacle_frustums.insert(
      dynamic_obstacle_frustums.end(),
      std::make_move_iterator(extra_dynamic_clearing_frustums.begin()),
      std::make_move_iterator(extra_dynamic_clearing_frustums.end()));
  if (dynamic_obstacle_frustums.size() > 0) {
    ROS_DEBUG_THROTTLE(10, "Number of dynamic clearing frustums: %zu",
                       dynamic_obstacle_frustums.size());
  }
  _frustum_markers.markers.clear();
  if (!clearing_readings.empty()) {
    obs_frustums.reserve(clearing_readings.size());

    for (const observation::MeasurementReading& reading : clearing_readings) {
      std::unique_ptr<geometry::Frustum> frustum =
          (reading._frustrum_factory)();
      frustum->SetPosition(reading._origin);
      frustum->SetOrientation(reading._orientation);
      frustum->TransformModel();

      visualization_msgs::MarkerArray frustum_marker;
      frustum->GetVisualizationMarker(frustum_marker);
      AddVisualizationMarker(reading._source_name, frustum_marker);
      obs_frustums.emplace_back(std::move(frustum), reading._decay_acceleration,
                                reading._voxel_class);
      UpdateLastReadings(reading);
    }
    if (!_frustum_markers.markers.empty()) {
      _frustum_viz_pub.publish(_frustum_markers);
    }
  }
  TemporalClearAndGenerateCostmap(obs_frustums, cleared_cells,
                                  dynamic_obstacle_frustums);
  return;
}

void SpatioTemporalVoxelGrid::AddVisualizationMarker(
    const std::string& source_name,
    const visualization_msgs::MarkerArray& frustum_marker) {
  auto color_it = _source_colors.find(source_name);
  if (color_it == _source_colors.end()) {
    const std::array<float, 3>& rgb =
        kSourceColors[_source_colors.size() % kSourceColors.size()];
    std_msgs::ColorRGBA color;
    color.r = rgb[0];
    color.g = rgb[1];
    color.b = rgb[2];
    color.a = kSourceColorAlpha;
    color_it = _source_colors.emplace(source_name, color).first;
  }

  // One namespace per source gives rviz one checkbox per frustum.
  int marker_id = 0;
  for (const auto& marker : frustum_marker.markers) {
    visualization_msgs::Marker mod_marker = marker;
    mod_marker.ns = source_name;
    mod_marker.id = marker_id++;
    mod_marker.color = color_it->second;
    _frustum_markers.markers.push_back(mod_marker);
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::TemporalClearAndGenerateCostmap(
    std::vector<frustum_model>& frustums,
    std::unordered_set<occupany_cell>& cleared_cells,
    std::vector<std::unique_ptr<geometry::IClearingFrustum>>&
        dynamic_obstacle_frustums)
/*****************************************************************************/
{
  // sample time once for all clearing readings
  const double cur_time = ros::Time::now().toSec();

  // An empty class grid means every voxel is generic; skip the per-voxel read.
  const bool needs_class_check = !_class_grid->empty();

  // check each point in the grid for inclusion in a frustum
  openvdb::DoubleGrid::Accessor value_accessor = _grid->getAccessor();
  openvdb::Int32Grid::Accessor class_accessor = _class_grid->getAccessor();
  openvdb::DoubleGrid::ValueOnCIter cit_grid = _grid->cbeginValueOn();
  for (cit_grid; cit_grid.test(); ++cit_grid) {
    const openvdb::Coord pt_index(cit_grid.getCoord());
    const openvdb::Vec3d pose_world = this->IndexToWorld(pt_index);
    const VoxelClass cls = needs_class_check
                               ? ToVoxelClass(class_accessor.getValue(pt_index))
                               : VoxelClass::kGeneric;
    const VoxelClassPolicy& policy = _class_table.GetPolicy(cls);

    bool frustum_cycle = false;
    bool cleared_point = false;

    const double time_since_marking = cur_time - cit_grid.getValue();
    const double base_duration_to_decay =
        GetTemporalClearingDuration(time_since_marking, policy.decay_seconds);

    if (policy.cleared_by_frustums) {
      for (std::vector<frustum_model>::iterator frustum_it = frustums.begin();
           frustum_it != frustums.end(); ++frustum_it) {
        if (!frustum_it->frustum) {
          continue;
        }
        // A frustum only clears voxels of its own class.
        if (frustum_it->source_class != cls) {
          continue;
        }

        if (frustum_it->frustum->IsInside(pose_world)) {
          frustum_cycle = true;

          const double frustum_acceleration = GetFrustumAcceleration(
              time_since_marking, frustum_it->accel_factor);

          const double time_until_decay =
              base_duration_to_decay - frustum_acceleration;
          if (time_until_decay < 0.) {
            // expired by acceleration
            cleared_point = true;
            if (!this->ClearGridPoint(pt_index, value_accessor,
                                      class_accessor)) {
              ROS_WARN_THROTTLE(5.0, "Failed to clear point.");
            }
            break;
          } else {
            const double updated_mark =
                cit_grid.getValue() - frustum_acceleration;
            if (!this->MarkGridPoint(pt_index, updated_mark, value_accessor)) {
              ROS_WARN("Failed to update mark.");
            }
            break;
          }
        }
      }
    }

    // Check if the point is in a dynamic obstacle clearing frustum.
    // dynamic_obstacle_frustums also holds the robot motion frustums and
    // extra_dynamic_clearing_frustums.
    // TODO(ATK-925): Read a separate cleared_by.dynamic_objects key.
    if (policy.cleared_by_dynamic_obstacles) {
      for (const std::unique_ptr<geometry::IClearingFrustum>& frustum :
           dynamic_obstacle_frustums) {
        if (frustum->IsInside(pose_world)) {
          ROS_WARN_THROTTLE(10, "CLEARED DYNAMIC POINT:Point: [%f, %f, %f]",
                            pose_world[0], pose_world[1], pose_world[2]);
          frustum_cycle = true;
          cleared_point = true;
          if (!this->ClearGridPoint(pt_index, value_accessor, class_accessor)) {
            ROS_WARN_THROTTLE(5.0, "Failed to clear point.");
          }
          break;
        }
      }
    }

    // Accelerate decay for voxels in the inter-sensor blind spot
    if (!cleared_point && !frustum_cycle &&
        policy.decays_in_inter_sensor_prism && _inter_sensor_decay_prism &&
        _inter_sensor_decay_prism->IsInside(pose_world)) {
      frustum_cycle = true;

      const double inter_sensor_acceleration = GetFrustumAcceleration(
          time_since_marking,
          _inter_sensor_decay_prism->decay_acceleration_factor());

      const double time_until_decay =
          base_duration_to_decay - inter_sensor_acceleration;
      if (time_until_decay < 0.) {
        cleared_point = true;
        if (!this->ClearGridPoint(pt_index, value_accessor, class_accessor)) {
          ROS_WARN("Failed to clear point.");
        }
      } else {
        const double updated_mark =
            cit_grid.getValue() - inter_sensor_acceleration;
        if (!this->MarkGridPoint(pt_index, updated_mark, value_accessor)) {
          ROS_WARN("Failed to update mark.");
        }
      }
    }

    if (!cleared_point && policy.cleared_by_front_blind_spot &&
        IsInsideFrontBlindSpot(pose_world)) {
      frustum_cycle = true;
      cleared_point = true;
      if (!this->ClearGridPoint(pt_index, value_accessor, class_accessor)) {
        ROS_WARN_THROTTLE(5.0, "Failed to clear point.");
      }
    }

    // if not inside any, check against nominal decay model
    if (!frustum_cycle) {
      if (IsObstacleInSensorDeadZone(pose_world)) {
        ROS_WARN_THROTTLE(5.,
                          "Obstacle in sensor dead zone. Point: [%f, %f, %f]",
                          pose_world[0], pose_world[1], pose_world[2]);
      } else if (base_duration_to_decay < 0.) {
        // expired by temporal clearing
        cleared_point = true;
        if (!this->ClearGridPoint(pt_index, value_accessor, class_accessor)) {
          ROS_WARN_THROTTLE(5.0, "Failed to clear point.");
        }
      }
    }

    if (cleared_point) {
      cleared_cells.insert(occupany_cell(pose_world[0], pose_world[1]));
    } else {
      // if here, we can add to costmap and PC2
      PopulateCostmapAndPointcloud(pt_index, pose_world, cls);
    }
  }

  // free memory taken by expired voxels
  _grid->pruneGrid();
  _class_grid->pruneGrid();
}

/*****************************************************************************/
std::vector<openvdb::Vec3d> SpatioTemporalVoxelGrid::GetVoxelsAtXY(
    double x, double y, double tolerance) const
/*****************************************************************************/
{
  double squared_tolerance = tolerance * tolerance;
  std::vector<openvdb::Vec3d> voxels_at_xy;

  // Iterate over all active voxels in the grid
  openvdb::DoubleGrid::ValueOnCIter cit_grid = _grid->cbeginValueOn();
  for (; cit_grid.test(); ++cit_grid) {
    const openvdb::Coord pt_index(cit_grid.getCoord());
    const openvdb::Vec3d voxel_world = this->IndexToWorld(pt_index);

    // Check if this voxel is at the query XY location (within tolerance)
    const double dx = voxel_world.x() - x;
    const double dy = voxel_world.y() - y;
    const double squared_xy_dist = dx * dx + dy * dy;

    if (squared_xy_dist <= squared_tolerance) {
      voxels_at_xy.push_back(voxel_world);
    }
  }

  return voxels_at_xy;
}

bool SpatioTemporalVoxelGrid::IsPointInLastSensorFrustums(
    const openvdb::Vec3d& pose) const {
  for (const LastReading& reading : last_readings_) {
    if (reading.frustum->IsInside(pose)) {
      return true;
    }
  }
  return false;
}

std::optional<openvdb::Vec3d> SpatioTemporalVoxelGrid::CheckBox(
    const openvdb::Vec3d& min_corner, const openvdb::Vec3d& max_corner) const {
  // 3. Convert World BBox to Index BBox
  // This function handles the complex transformation, including non-uniform
  // scale/rotation. We use worldToIndexCellCentered to ensure the resulting
  // CoordBBox covers all relevant *voxel centers* inside the world space box.
  auto transform = _grid->transform();

  openvdb::Coord index_min = transform.worldToIndexCellCentered(min_corner);
  openvdb::Coord index_max = transform.worldToIndexCellCentered(max_corner);
  openvdb::CoordBBox index_bbox(index_min, index_max);

  // 4. Iterate over Active Voxels in the Index BBox

  // The iterator is constrained by the calculated index_bbox
  for (openvdb::DoubleGrid::ValueOnCIter iter = _grid->cbeginValueOn(); iter;
       ++iter) {
    if (!index_bbox.isInside(iter.getCoord())) {
      continue;
    }
    // Convert the index back to world space for output
    openvdb::Vec3d active_voxel_in_box =
        transform.indexToWorld(iter.getCoord());
    if (IsInsideFrontBlindSpot(active_voxel_in_box)) {
      continue;
    }
    if (IsPointInLastSensorFrustums(active_voxel_in_box)) {
      continue;
    }
    return active_voxel_in_box;
  }
  return std::nullopt;
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::PopulateCostmapAndPointcloud(
    const openvdb::Coord& pt_index, const openvdb::Vec3d& pose_world,
    VoxelClass cls)
/*****************************************************************************/
{
  const VoxelClassPolicy& policy = _class_table.GetPolicy(cls);
  if (_class_map_recording && policy.publish_class_map) {
    const VoxelColumn column{pt_index.x(), pt_index.y()};
    if (_class_map.empty() || _class_map.back().column != column) {
      _class_map.push_back({column, 0});
    }
    _class_map.back().mask |= ToClassBit(cls);
  }

  // add the world point to the pointcloud and costmap
  const bool publish_class_point = policy.publish_class_voxels;
  if (_pub_voxels || publish_class_point) {
    geometry_msgs::Point32 point;
    point.x = pose_world[0];
    point.y = pose_world[1];
    point.z = pose_world[2];
    if (_pub_voxels) {
      _grid_points->push_back(point);
    }
    if (publish_class_point) {
      _class_points[static_cast<std::size_t>(cls)].push_back(point);
    }
  }

  std::unordered_map<occupany_cell, uint>::iterator cell;
  cell = _cost_map->find(occupany_cell(pose_world[0], pose_world[1]));
  if (cell != _cost_map->end()) {
    cell->second += 1;
  } else {
    _cost_map->insert(
        std::make_pair(occupany_cell(pose_world[0], pose_world[1]), 1));
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::Mark(
    const std::vector<observation::MeasurementReading>& marking_readings)
/*****************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);

  std::unordered_map<std::size_t, const observation::MeasurementReading*>
      newest_reading_by_source;

  // Buffers list observations newest first; streaks count oldest first.
  // tbb::parallel_do(marking_readings, *this); /*must do via merged trees*/
  for (const observation::MeasurementReading* reading :
       GetReadingsOldestFirstPerSource(marking_readings)) {
    (*this)(*reading);

    const bool is_creation_gated =
        observation::IsCreationGated(reading->_hit_streak_policy);
    const bool is_promotion_gated =
        IsPromotionGated(_class_table.GetPolicy(reading->_voxel_class));
    if (reading->_marking && (is_creation_gated || is_promotion_gated)) {
      // Readings of a source come oldest first, so the last is the newest.
      newest_reading_by_source[reading->_source_index] = reading;
    }
  }

  if (!newest_reading_by_source.empty()) {
    EraseBrokenHitStreaks(newest_reading_by_source);
  }
  return;
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::operator()(
    const observation::MeasurementReading& obs) const
/*****************************************************************************/
{
  if (!obs._marking) {
    return;
  }

  const float mark_range_2 =
      obs._obstacle_range_in_m * obs._obstacle_range_in_m;
  const double cur_time = ros::Time::now().toSec();

  const VoxelClass source_class = obs._voxel_class;
  const VoxelClassPolicy& source_policy = _class_table.GetPolicy(source_class);
  const int32_t source_priority = source_policy.priority;
  const bool is_promotion_gated = IsPromotionGated(source_policy);
  const bool is_creation_gated =
      observation::IsCreationGated(obs._hit_streak_policy);
  // Only the buffer numbers observations; unnumbered ones start no streak.
  const bool is_observation_numbered = obs._observation_sequence_number != 0;
  if ((is_promotion_gated || is_creation_gated) && !is_observation_numbered) {
    ROS_ERROR_THROTTLE(5.0,
                       "Source '%s' delivered an unnumbered observation; the "
                       "observation counts toward no hit streak, so the "
                       "observation marks without the creation gate and "
                       "promotes no voxel.",
                       obs._source_name.c_str());
  }
  const std::optional<double>& store_at_z = source_policy.store_at_z;
  // Only a generic source leaves the class grid empty for the whole cloud.
  const bool needs_class_check =
      source_class != VoxelClass::kGeneric || !_class_grid->empty();

  openvdb::DoubleGrid::Accessor value_accessor = _grid->getAccessor();
  openvdb::Int32Grid::Accessor class_accessor = _class_grid->getAccessor();

  const sensor_msgs::PointCloud2& cloud = *(obs._cloud);
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

  // A point this close to the sensor origin is invalid.
  constexpr double kMinMarkingDistance = 0.01;  // meters
  const double min_mark_range =
      std::max(kMinMarkingDistance, obs._min_obstacle_range_in_m);
  const double min_mark_range_2 = min_mark_range * min_mark_range;

  for (iter_x, iter_y, iter_z; iter_x != iter_x.end();
       ++iter_x, ++iter_y, ++iter_z) {
    float distance_2 = (*iter_x - obs._origin.x) * (*iter_x - obs._origin.x) +
                       (*iter_y - obs._origin.y) * (*iter_y - obs._origin.y) +
                       (*iter_z - obs._origin.z) * (*iter_z - obs._origin.z);
    if (distance_2 > mark_range_2 || distance_2 < min_mark_range_2) {
      continue;
    }

    double x = *iter_x < 0 ? *iter_x - _voxel_size : *iter_x;
    double y = *iter_y < 0 ? *iter_y - _voxel_size : *iter_y;
    const double point_z = store_at_z.value_or(*iter_z);
    double z = point_z < 0 ? point_z - _voxel_size : point_z;

    openvdb::Vec3d mark_grid(this->WorldToIndex(openvdb::Vec3d(x, y, z)));
    const openvdb::Coord coord(mark_grid[0], mark_grid[1], mark_grid[2]);

    VoxelClass current_class = VoxelClass::kGeneric;
    int32_t current_priority = 0;
    if (needs_class_check) {
      current_class = ToVoxelClass(class_accessor.getValue(coord));
      current_priority = _class_table.GetPolicy(current_class).priority;
    }

    if (source_priority < current_priority) {
      continue;
    }

    // Set when the creation gate already recorded this observation's hit.
    std::optional<int32_t> recorded_hits;
    // The creation gate fails open on an unnumbered observation.
    if (is_creation_gated && is_observation_numbered &&
        !value_accessor.isValueOn(coord)) {
      recorded_hits = RecordVoxelHit(coord, obs);
      if (*recorded_hits < obs._hit_streak_policy.hits_to_create) {
        continue;
      }
      // Once the voxel exists, only promotion reads the streak.
      if (!is_promotion_gated) {
        EraseHitStreak(coord, obs._source_index);
      }
    }

    VoxelClass mark_class = source_class;
    if (is_promotion_gated && source_priority > current_priority) {
      const bool passes_promotion_gate =
          is_observation_numbered &&
          (recorded_hits ? *recorded_hits : RecordVoxelHit(coord, obs)) >=
              source_policy.hits_to_promote;
      if (passes_promotion_gate) {
        EraseHitStreak(coord, obs._source_index);
      } else if (current_class != VoxelClass::kGeneric) {
        continue;
      } else {
        mark_class = VoxelClass::kGeneric;
      }
    }

    if (!this->MarkClassifiedPoint(coord, cur_time, mark_class, value_accessor,
                                   class_accessor)) {
      ROS_WARN("Failed to mark point.");
    }
  }
  return;
}

/*****************************************************************************/
std::unordered_map<occupany_cell, uint>*
SpatioTemporalVoxelGrid::GetFlattenedCostmap()
/*****************************************************************************/
{
  return _cost_map;
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::SetClassMapRecording(bool enabled)
/*****************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);
  _class_map_recording = enabled;
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::TakeClassMap(ClassMapColumns* columns)
/*****************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);
  columns->swap(_class_map);
}

/*****************************************************************************/
double SpatioTemporalVoxelGrid::GetTemporalClearingDuration(
    double time_delta, double decay_seconds)
/*****************************************************************************/
{
  // The decay model is global; only the duration is per class.
  if (_decay_model == 0)  // linear
  {
    return decay_seconds - time_delta;
  } else if (_decay_model == 1)  // exponential
  {
    return decay_seconds * std::exp(-time_delta);
  }
  return decay_seconds;  // PERSISTENT
}

/*****************************************************************************/
double SpatioTemporalVoxelGrid::GetFrustumAcceleration(
    const double& time_delta, const double& acceleration_factor)
/*****************************************************************************/
{
  const double acceleration =
      1. / 6. * acceleration_factor * (time_delta * time_delta * time_delta);
  return acceleration;
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::FillPointCloud(
    const std::vector<geometry_msgs::Point32>& points,
    sensor_msgs::PointCloud2::Ptr& pc2) const
/*****************************************************************************/
{
  pc2->width = points.size();
  pc2->height = 1;
  pc2->is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(*pc2);

  modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::PointField::FLOAT32,
                                "y", 1, sensor_msgs::PointField::FLOAT32, "z",
                                1, sensor_msgs::PointField::FLOAT32);
  modifier.setPointCloud2FieldsByString(1, "xyz");

  sensor_msgs::PointCloud2Iterator<float> iter_x(*pc2, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(*pc2, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(*pc2, "z");

  for (const geometry_msgs::Point32& point : points) {
    *iter_x = point.x;
    *iter_y = point.y;
    *iter_z = point.z;
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::GetAllVoxelsPointCloud(
    sensor_msgs::PointCloud2::Ptr& pc2) const
/*****************************************************************************/
{
  FillPointCloud(*_grid_points, pc2);
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::GetClassPointCloud(
    VoxelClass cls, sensor_msgs::PointCloud2::Ptr& pc2) const
/*****************************************************************************/
{
  FillPointCloud(_class_points[static_cast<std::size_t>(cls)], pc2);
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::ResetGrid(void)
/*****************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);

  // clear the voxel grid
  try {
    _grid->clear();
    _class_grid->clear();
    _hit_streaks.clear();
    if (this->IsGridEmpty()) {
      return true;
    }
  } catch (...) {
    ROS_WARN("Failed to reset costmap, please try again.");
  }
  return false;
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::EraseHitStreaksOfSource(std::size_t source_index)
/*****************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);
  for (auto it = _hit_streaks.begin(); it != _hit_streaks.end();) {
    if (it->first.source_index == source_index) {
      it = _hit_streaks.erase(it);
    } else {
      ++it;
    }
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::EraseAllHitStreaks(void)
/*****************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);
  _hit_streaks.clear();
}

/*****************************************************************************************************************/
void SpatioTemporalVoxelGrid::ResetGridArea(const occupany_cell& start,
                                            const occupany_cell& end,
                                            bool invert_area)
/*****************************************************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);

  _hit_streaks.clear();

  openvdb::DoubleGrid::Accessor value_accessor = _grid->getAccessor();
  openvdb::Int32Grid::Accessor class_accessor = _class_grid->getAccessor();
  openvdb::DoubleGrid::ValueOnCIter cit_grid = _grid->cbeginValueOn();
  for (cit_grid; cit_grid.test(); ++cit_grid) {
    const openvdb::Coord pt_index(cit_grid.getCoord());
    const openvdb::Vec3d pose_world = this->IndexToWorld(pt_index);

    const bool in_x_range = pose_world.x() > start.x && pose_world.x() < end.x;
    const bool in_y_range = pose_world.y() > start.y && pose_world.y() < end.y;
    const bool in_range = in_x_range && in_y_range;

    if (in_range == invert_area) {
      ClearGridPoint(pt_index, value_accessor, class_accessor);
    }
  }
}

/*****************************************************************************/
std::size_t SpatioTemporalVoxelGrid::ClearClassVoxels(VoxelClass cls)
/*****************************************************************************/
{
  boost::unique_lock<boost::mutex> lock(_grid_lock);

  if (cls == VoxelClass::kGeneric) {
    return 0;
  }

  // Clearing a voxel now would break the loop below.
  const int32_t target_id = ToClassId(cls);
  std::vector<openvdb::Coord> voxels_to_clear;
  for (openvdb::Int32Grid::ValueOnCIter cit = _class_grid->cbeginValueOn();
       cit.test(); ++cit) {
    if (cit.getValue() == target_id) {
      voxels_to_clear.push_back(cit.getCoord());
    }
  }

  openvdb::DoubleGrid::Accessor value_accessor = _grid->getAccessor();
  openvdb::Int32Grid::Accessor class_accessor = _class_grid->getAccessor();
  for (const openvdb::Coord& coord : voxels_to_clear) {
    if (!ClearGridPoint(coord, value_accessor, class_accessor)) {
      ROS_WARN_THROTTLE(5.0, "Failed to clear point.");
    }
  }

  for (auto it = _hit_streaks.begin(); it != _hit_streaks.end();) {
    if (it->second.source_class == cls) {
      it = _hit_streaks.erase(it);
    } else {
      ++it;
    }
  }

  _grid->pruneGrid();
  _class_grid->pruneGrid();
  return voxels_to_clear.size();
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::MarkGridPoint(
    const openvdb::Coord& pt, double value,
    openvdb::DoubleGrid::Accessor& value_accessor) const
/*****************************************************************************/
{
  // marking the OpenVDB set
  value_accessor.setValueOn(pt, value);
  return value_accessor.getValue(pt) == value;
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::MarkClassifiedPoint(
    const openvdb::Coord& pt, double mark_time, VoxelClass cls,
    openvdb::DoubleGrid::Accessor& value_accessor,
    openvdb::Int32Grid::Accessor& class_accessor) const
/*****************************************************************************/
{
  // Generic is the background, so storing it is redundant.
  if (cls != VoxelClass::kGeneric) {
    class_accessor.setValueOn(pt, ToClassId(cls));
  }
  value_accessor.setValueOn(pt, mark_time);
  return value_accessor.getValue(pt) == mark_time;
}

/*****************************************************************************/
int32_t SpatioTemporalVoxelGrid::RecordVoxelHit(
    const openvdb::Coord& pt, const observation::MeasurementReading& obs) const
/*****************************************************************************/
{
  VoxelHitStreak& streak =
      _hit_streaks
          .try_emplace(VoxelSourceKey{pt, obs._source_index},
                       VoxelHitStreak{obs._voxel_class})
          .first->second;
  return streak.RecordHit(obs._observation_sequence_number,
                          obs._cloud->header.stamp, obs._hit_streak_policy);
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::EraseHitStreak(const openvdb::Coord& pt,
                                             std::size_t source_index) const
/*****************************************************************************/
{
  _hit_streaks.erase(VoxelSourceKey{pt, source_index});
}

/*****************************************************************************/
int32_t SpatioTemporalVoxelGrid::VoxelHitStreak::RecordHit(
    uint64_t observation_sequence_number, const ros::Time& observation_stamp,
    const observation::HitStreakPolicy& hit_streak_policy)
/*****************************************************************************/
{
  // Observations at or below the last hit were counted already.
  if (hits > 0 &&
      observation_sequence_number <= last_hit_observation_sequence_number) {
    return hits;
  }
  const bool streak_continues =
      hits > 0 && !IsBrokenBefore(observation_sequence_number,
                                  observation_stamp, hit_streak_policy);
  hits = streak_continues ? hits + 1 : 1;
  last_hit_observation_sequence_number = observation_sequence_number;
  last_hit_stamp = observation_stamp;
  return hits;
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::VoxelHitStreak::IsBrokenBefore(
    uint64_t observation_sequence_number, const ros::Time& observation_stamp,
    const observation::HitStreakPolicy& hit_streak_policy) const
/*****************************************************************************/
{
  if (observation_sequence_number <= last_hit_observation_sequence_number) {
    return false;
  }
  // Every observation between the last hit and this hit is a miss.
  const uint64_t consecutive_misses =
      observation_sequence_number - last_hit_observation_sequence_number - 1;
  if (consecutive_misses >=
      static_cast<uint64_t>(hit_streak_policy.misses_to_break)) {
    return true;
  }
  // A stamp before the last hit means the clock jumped back.
  const double seconds_since_last_hit =
      (observation_stamp - last_hit_stamp).toSec();
  return seconds_since_last_hit < 0.0 ||
         seconds_since_last_hit >= hit_streak_policy.seconds_to_break;
}

/*****************************************************************************/
void SpatioTemporalVoxelGrid::EraseBrokenHitStreaks(
    const std::unordered_map<std::size_t,
                             const observation::MeasurementReading*>&
        newest_reading_by_source)
/*****************************************************************************/
{
  // A streak the next hit would not continue holds nothing worth keeping.
  for (auto it = _hit_streaks.begin(); it != _hit_streaks.end();) {
    const auto newest_reading_entry =
        newest_reading_by_source.find(it->first.source_index);
    if (newest_reading_entry == newest_reading_by_source.end()) {
      ++it;
      continue;
    }
    const observation::MeasurementReading& newest_reading =
        *newest_reading_entry->second;
    // The earliest next hit is the observation after the batch's newest.
    const uint64_t next_observation_sequence_number =
        newest_reading._observation_sequence_number + 1;
    if (it->second.IsBrokenBefore(next_observation_sequence_number,
                                  newest_reading._cloud->header.stamp,
                                  newest_reading._hit_streak_policy)) {
      it = _hit_streaks.erase(it);
    } else {
      ++it;
    }
  }
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::ClearGridPoint(
    const openvdb::Coord& pt, openvdb::DoubleGrid::Accessor& value_accessor,
    openvdb::Int32Grid::Accessor& class_accessor) const
/*****************************************************************************/
{
  if (value_accessor.isValueOn(pt)) {
    value_accessor.setValueOff(pt, _background_value);
  }
  if (class_accessor.isValueOn(pt)) {
    class_accessor.setValueOff(pt, ToClassId(VoxelClass::kGeneric));
  }
  return !value_accessor.isValueOn(pt) && !class_accessor.isValueOn(pt);
}

/*****************************************************************************/
openvdb::Vec3d SpatioTemporalVoxelGrid::IndexToWorld(
    const openvdb::Coord& coord) const
/*****************************************************************************/
{
  // Applies tranform stored in getTransform.
  openvdb::Vec3d pose_world = _grid->indexToWorld(coord);

  // Using the center for world coordinate
  const double& center_offset = _voxel_size / 2.0;
  pose_world[0] += center_offset;
  pose_world[1] += center_offset;
  pose_world[2] += center_offset;

  return pose_world;
}

void SpatioTemporalVoxelGrid::UpdateLastReadings(
    const observation::MeasurementReading& reading) {
  for (auto& last_reading : last_readings_) {
    if (last_reading.source_name != reading._source_name) {
      continue;
    }
    if (last_reading.time >= reading._cloud->header.stamp) {
      return;
    }
    // If found, update it if the time is newer
    last_reading.time = reading._cloud->header.stamp;
    last_reading.frustum = reading._frustrum_factory();
    last_reading.frustum->SetPosition(reading._origin);
    last_reading.frustum->SetOrientation(reading._orientation);
    last_reading.frustum->TransformModel();
    return;
  }

  // If not found, add it to the list
  last_readings_.push_back(LastReading{.time = reading._cloud->header.stamp,
                                       .source_name = reading._source_name,
                                       .frustum = reading._frustrum_factory()});
  last_readings_.back().frustum->SetPosition(reading._origin);
  last_readings_.back().frustum->SetOrientation(reading._orientation);
  last_readings_.back().frustum->TransformModel();
  return;
}

/*****************************************************************************/
openvdb::Vec3d SpatioTemporalVoxelGrid::WorldToIndex(
    const openvdb::Vec3d& vec) const
/*****************************************************************************/
{
  // Applies inverse tranform stored in getTransform.
  return _grid->worldToIndex(vec);
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::IsInsideFrontBlindSpot(
    const openvdb::Vec3d& point) const
/*****************************************************************************/
{
  return std::any_of(
      _front_blind_spot_clearing_prisms.begin(),
      _front_blind_spot_clearing_prisms.end(),
      [&point](const std::unique_ptr<geometry::FootprintClearingPrism>& prism) {
        return prism->IsInside(point);
      });
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::IsGridEmpty(void) const
/*****************************************************************************/
{
  // Returns grid's population status
  return _grid->empty();
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::IsObstacleInSensorDeadZone(
    const openvdb::Vec3d& point) const
/*****************************************************************************/
{
  if (!_safety_zone_frustum) {
    return false;
  }
  return _safety_zone_frustum->IsInside(point);
}

/*****************************************************************************/
bool SpatioTemporalVoxelGrid::SaveGrid(const std::string& file_name,
                                       double& map_size_bytes)
/*****************************************************************************/
{
  try {
    openvdb::io::File file(file_name + ".vdb");
    openvdb::GridPtrVec grids = {_grid, _class_grid};
    file.write(grids);
    file.close();
    map_size_bytes = _grid->memUsage() + _class_grid->memUsage();
    return true;
  } catch (...) {
    map_size_bytes = 0.;
    return false;
  }
  return false;  // best offense is a good defense
}

};  // namespace volume_grid
