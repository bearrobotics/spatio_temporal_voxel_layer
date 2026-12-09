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

#include "spatio_temporal_voxel_layer/dynamic_object_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <utility>

#include "bearlib/ros/param_loader.h"
#include "boost/geometry.hpp"
#include "spatio_temporal_voxel_layer/frustum_models/bounded_polygons_frustum.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

namespace spatio_temporal_voxel_layer {

namespace {

using BoostPoint = DynamicObstacleReading::BoostPoint;

constexpr float kOutlineWidthM = 0.03F;

bool IsFinite(const geometry_msgs::Pose& pose) {
  return std::isfinite(pose.position.x) && std::isfinite(pose.position.y) &&
         std::isfinite(pose.orientation.x) &&
         std::isfinite(pose.orientation.y) &&
         std::isfinite(pose.orientation.z) && std::isfinite(pose.orientation.w);
}

std::array<BoostPoint, 4> ToFootprintCorners(
    const DynamicObjectReading& reading, double margin_m) {
  const double half_length = (reading.length_m / 2.0) + margin_m;
  const double half_width = (reading.width_m / 2.0) + margin_m;
  const double cos_yaw = std::cos(reading.yaw);
  const double sin_yaw = std::sin(reading.yaw);
  const std::array<std::pair<double, double>, 4> offsets = {
      {{half_length, half_width},
       {-half_length, half_width},
       {-half_length, -half_width},
       {half_length, -half_width}}};
  std::array<BoostPoint, 4> corners;
  for (std::size_t i = 0; i < offsets.size(); ++i) {
    const auto& [along, across] = offsets[i];
    corners[i] =
        BoostPoint(static_cast<float>(reading.center.x() + (cos_yaw * along) -
                                      (sin_yaw * across)),
                   static_cast<float>(reading.center.y() + (sin_yaw * along) +
                                      (cos_yaw * across)));
  }
  return corners;
}

}  // namespace

std::optional<DynamicObjectReading> ToDynamicObjectReading(
    const bear_msgs::Object& object, const ros::Time& received_time) {
  const geometry_msgs::Quaternion& orientation = object.center_pose.orientation;
  const double squared_norm =
      (orientation.x * orientation.x) + (orientation.y * orientation.y) +
      (orientation.z * orientation.z) + (orientation.w * orientation.w);
  const bool has_valid_sides = std::isfinite(object.object_length) &&
                               std::isfinite(object.object_width) &&
                               object.object_length > 0.0F &&
                               object.object_width > 0.0F;
  if (!object.is_dynamic || !object.is_valid_pose ||
      !IsFinite(object.center_pose) || squared_norm <= 0.0 ||
      !has_valid_sides) {
    return std::nullopt;
  }
  DynamicObjectReading reading;
  reading.object_id = object.object_id;
  reading.received_time = received_time;
  reading.center = Eigen::Vector2d(object.center_pose.position.x,
                                   object.center_pose.position.y);
  reading.yaw = tf2::getYaw(orientation);
  reading.length_m = object.object_length;
  reading.width_m = object.object_width;
  return reading;
}

std::optional<DynamicObjectClearingParams> DynamicObjectClearingParams::Load(
    ros::NodeHandle& nh) {
  using bear::lib::ros::LoadOptionalParam;

  const auto enable = LoadOptionalParam<bool>(nh, "enable");
  const auto topic = LoadOptionalParam<std::string>(nh, "topic");
  const auto past_time_window_s =
      LoadOptionalParam<double>(nh, "past_time_window_s");
  const auto footprint_margin_m =
      LoadOptionalParam<double>(nh, "footprint_margin_m");
  const auto publish_visualization =
      LoadOptionalParam<bool>(nh, "publish_visualization");
  if (!enable || !topic || !past_time_window_s || !footprint_margin_m ||
      !publish_visualization) {
    return std::nullopt;
  }

  DynamicObjectClearingParams params;
  params.enable = *enable;
  params.topic = *topic;
  params.publish_visualization = *publish_visualization;
  params.tracker.past_time_window_s = *past_time_window_s;
  params.tracker.footprint_margin_m = *footprint_margin_m;
  return params;
}

bool DynamicObjectTracker::Config::IsValid() const {
  if (!std::isfinite(past_time_window_s) || past_time_window_s <= 0.0) {
    ROS_ERROR(
        "dynamic_object_clearing: past_time_window_s must be finite and "
        "> 0, got %f",
        past_time_window_s);
    return false;
  }
  if (!std::isfinite(footprint_margin_m) || footprint_margin_m < 0.0) {
    ROS_ERROR(
        "dynamic_object_clearing: footprint_margin_m must be finite and "
        ">= 0, got %f",
        footprint_margin_m);
    return false;
  }
  return true;
}

std::unique_ptr<DynamicObjectTracker> DynamicObjectTracker::Create(
    const Config& config) {
  if (!config.IsValid()) {
    return nullptr;
  }
  return std::unique_ptr<DynamicObjectTracker>(
      new DynamicObjectTracker(config));
}

DynamicObjectTracker::DynamicObjectTracker(const Config& config)
    : config_(config) {}

bool IsInTimeWindow(const DynamicObjectReading& reading, const ros::Time& now,
                    double past_time_window_s) {
  const double age_s = (now - reading.received_time).toSec();
  return age_s >= 0.0 && age_s <= past_time_window_s;
}

FootprintsByObjectId DynamicObjectTracker::AddReadingsAndGetFootprints(
    const std::vector<DynamicObjectReading>& readings, const ros::Time& now) {
  for (const DynamicObjectReading& reading : readings) {
    readings_by_object_id_[reading.object_id].push_back(reading);
  }
  ForgetOldReadings(now);

  FootprintsByObjectId footprints_by_object_id;
  for (const auto& [object_id, object_readings] : readings_by_object_id_) {
    footprints_by_object_id.emplace(object_id, ToFootprints(object_readings));
  }
  return footprints_by_object_id;
}

std::vector<std::unique_ptr<geometry::IClearingFrustum>> ToClearingFrustums(
    FootprintsByObjectId footprints_by_object_id) {
  std::vector<std::unique_ptr<geometry::IClearingFrustum>> frustums;
  frustums.reserve(footprints_by_object_id.size());
  for (auto& id_and_footprints : footprints_by_object_id) {
    frustums.push_back(std::make_unique<geometry::BoundedPolygons>(
        std::move(id_and_footprints.second)));
  }
  return frustums;
}

void DynamicObjectTracker::ForgetOldReadings(const ros::Time& now) {
  for (auto it = readings_by_object_id_.begin();
       it != readings_by_object_id_.end();) {
    std::deque<DynamicObjectReading>& object_readings = it->second;
    object_readings.erase(
        std::remove_if(object_readings.begin(), object_readings.end(),
                       [&](const DynamicObjectReading& reading) {
                         return !IsInTimeWindow(reading, now,
                                                config_.past_time_window_s);
                       }),
        object_readings.end());
    it = object_readings.empty() ? readings_by_object_id_.erase(it)
                                 : std::next(it);
  }
}

geometry::BoundedPolygons::Polygons DynamicObjectTracker::ToFootprints(
    const std::deque<DynamicObjectReading>& readings) const {
  geometry::BoundedPolygons::Polygons footprints;
  for (const DynamicObjectReading& reading : readings) {
    geometry::BoundedPolygons::Polygon& footprint = footprints.emplace_back();
    const std::array<BoostPoint, 4> corners =
        ToFootprintCorners(reading, config_.footprint_margin_m);
    for (const BoostPoint& corner : corners) {
      boost::geometry::append(footprint.outer(), corner);
    }
    boost::geometry::append(footprint.outer(), corners.front());
  }
  return footprints;
}

visualization_msgs::MarkerArray ToFootprintMarkers(
    const FootprintsByObjectId& footprints_by_object_id,
    const std::string& frame_id, const ros::Time& stamp) {
  visualization_msgs::MarkerArray marker_array;
  visualization_msgs::Marker& delete_all_marker =
      marker_array.markers.emplace_back();
  delete_all_marker.action = visualization_msgs::Marker::DELETEALL;

  for (const auto& [object_id, footprints] : footprints_by_object_id) {
    visualization_msgs::Marker& marker = marker_array.markers.emplace_back();
    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;
    marker.ns = "footprints";
    marker.id = static_cast<int32_t>(object_id);
    marker.type = visualization_msgs::Marker::LINE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = kOutlineWidthM;
    marker.color.r = 0.0F;
    marker.color.g = 0.8F;
    marker.color.b = 1.0F;
    marker.color.a = 1.0F;
    // Footprint rings are closed: each pair of consecutive points is an edge.
    for (const geometry::BoundedPolygons::Polygon& footprint : footprints) {
      const auto& ring = footprint.outer();
      for (std::size_t i = 1; i < ring.size(); ++i) {
        for (const BoostPoint& end : {ring[i - 1], ring[i]}) {
          geometry_msgs::Point& line_point = marker.points.emplace_back();
          line_point.x = boost::geometry::get<0>(end);
          line_point.y = boost::geometry::get<1>(end);
        }
      }
    }
  }
  return marker_array;
}

}  // namespace spatio_temporal_voxel_layer
