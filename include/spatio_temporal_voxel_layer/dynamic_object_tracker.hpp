/*********************************************************************
 *
 * Software License Agreement (LGPL 2.1)
 *
 *  Copyright (c) 2026, Bear Robotics, Inc.
 *  All rights reserved.
 *
 *  This library is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU Lesser General Public License as
 *  published by the Free Software Foundation; either version 2.1 of the
 *  License, or (at your option) any later version.
 *
 *  This library is distributed in the hope that it will be useful, but
 *  WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 *  Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU Lesser General Public
 *  License along with this library; if not, write to the Free Software
 *  Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston,
 *  MA 02110-1301 USA
 *
 * Author: Seung-Hun (Hoon) Han (seunghun.han@bearrobotics.ai)
 *********************************************************************/

#ifndef SPATIO_TEMPORAL_VOXEL_LAYER_DYNAMIC_OBJECT_TRACKER_HPP_
#define SPATIO_TEMPORAL_VOXEL_LAYER_DYNAMIC_OBJECT_TRACKER_HPP_

#include <Eigen/Dense>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "bear_msgs/Object.h"
#include "ros/ros.h"
#include "spatio_temporal_voxel_layer/dynamic_obstacle_reading.hpp"
#include "spatio_temporal_voxel_layer/frustum_models/bounded_polygons_frustum.h"
#include "spatio_temporal_voxel_layer/frustum_models/clearing_frustum.h"
#include "visualization_msgs/MarkerArray.h"

namespace spatio_temporal_voxel_layer {

// The box footprint of one moving object in the costmap global frame.
struct DynamicObjectReading {
  uint32_t object_id = 0;
  // Readings age from received_time, not from the list stamp.
  ros::Time received_time;
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  // Heading about +z, the direction of length_m.
  double yaw = 0.0;
  double length_m = 0.0;
  double width_m = 0.0;
};

// nullopt unless the object is dynamic, with a valid finite pose, a nonzero
// quaternion, and finite positive sides.
[[nodiscard]] std::optional<DynamicObjectReading> ToDynamicObjectReading(
    const bear_msgs::Object& object, const ros::Time& received_time);

// False for a reading older than past_time_window_s, or received after now,
// which a clock jump back leaves behind.
[[nodiscard]] bool IsInTimeWindow(const DynamicObjectReading& reading,
                                  const ros::Time& now,
                                  double past_time_window_s);

// The footprints one object had in the time window, by object id.
using FootprintsByObjectId =
    std::map<uint32_t, geometry::BoundedPolygons::Polygons>;

// Keeps every moving object box for past_time_window_s, one footprint per box.
// Clearing ignores the box height.
class DynamicObjectTracker {
 public:
  struct Config {
    // Logs the first invalid value.
    [[nodiscard]] bool IsValid() const;

    // How long after arrival a box still clears the box footprint.
    double past_time_window_s = -1.0;
    // Every box footprint grows by footprint_margin_m on each side.
    double footprint_margin_m = -1.0;
  };

  // nullptr when config is invalid.
  [[nodiscard]] static std::unique_ptr<DynamicObjectTracker> Create(
      const Config& config);

  // Also forgets every reading older than past_time_window_s or newer than now.
  [[nodiscard]] FootprintsByObjectId AddReadingsAndGetFootprints(
      const std::vector<DynamicObjectReading>& readings, const ros::Time& now);

  void ForgetAllReadings() { readings_by_object_id_.clear(); }

 private:
  explicit DynamicObjectTracker(const Config& config);

  void ForgetOldReadings(const ros::Time& now);
  [[nodiscard]] geometry::BoundedPolygons::Polygons ToFootprints(
      const std::deque<DynamicObjectReading>& readings) const;

  Config config_;
  std::map<uint32_t, std::deque<DynamicObjectReading>> readings_by_object_id_;
};

// The dynamic_object_clearing block of the layer.
struct DynamicObjectClearingParams {
  // nullopt when a key is missing or has the wrong type.
  [[nodiscard]] static std::optional<DynamicObjectClearingParams> Load(
      ros::NodeHandle& nh);

  bool enable = false;
  // bear_msgs/ObjectList of moving objects in the costmap global frame.
  std::string topic;
  bool publish_visualization = false;
  DynamicObjectTracker::Config tracker;
};

// One clearing frustum per object.
[[nodiscard]] std::vector<std::unique_ptr<geometry::IClearingFrustum>>
ToClearingFrustums(FootprintsByObjectId footprints_by_object_id);

// A DELETEALL marker, then one LINE_LIST of footprint outlines per object.
[[nodiscard]] visualization_msgs::MarkerArray ToFootprintMarkers(
    const FootprintsByObjectId& footprints_by_object_id,
    const std::string& frame_id, const ros::Time& stamp);

}  // namespace spatio_temporal_voxel_layer

#endif  // SPATIO_TEMPORAL_VOXEL_LAYER_DYNAMIC_OBJECT_TRACKER_HPP_
