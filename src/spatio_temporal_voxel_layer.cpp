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
 *  - Hashir Zahir (hashir.zahir@bearrobotics.ai)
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

#include "spatio_temporal_voxel_layer/spatio_temporal_voxel_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

#include "bearlib/ros/param_loader.h"
#include "spatio_temporal_voxel_layer/filter_factory.h"
#include "spatio_temporal_voxel_layer/indexed_param_keys.hpp"
#include "spatio_temporal_voxel_layer/robot_motion_tracker.hpp"
#include "tf/transform_listener.h"

namespace spatio_temporal_voxel_layer {

namespace {

using volume_grid::VoxelClass;
using volume_grid::VoxelClassPolicy;
using volume_grid::VoxelClassTable;

// The first prism keeps the unsuffixed name every robot type already uses.
std::string FrontBlindSpotPrismNamespace(int index) {
  const std::string base = "front_blind_spot_clearing_prism";
  return index == 1 ? base : base + std::to_string(index);
}

std::map<int, std::string> ConfiguredFrontBlindSpotPrisms(
    const ros::NodeHandle& nh) {
  // Three digits is already far more prisms than a blind spot needs.
  constexpr std::size_t kMaxPrismIndexDigits = 3;
  const IndexedKeyScan scan = ScanIndexedKeys(
      nh, FrontBlindSpotPrismNamespace(1), kMaxPrismIndexDigits);
  if (scan.error.has_value()) {
    switch (*scan.error) {
      case IndexedKeyError::kParamsUnreadable:
        ROS_FATAL_STREAM("Could not list the parameters under "
                         << scan.error_key
                         << "; an empty list here is indistinguishable from a "
                            "layer with no prisms, and would start navigation "
                            "with the blind spot uncleared.");
        break;
      case IndexedKeyError::kZeroPadded:
        ROS_FATAL_STREAM(scan.error_key
                         << " has a zero-padded prism index; number the "
                            "prisms from 2 without padding.");
        break;
      case IndexedKeyError::kTooManyDigits:
        ROS_FATAL_STREAM(scan.error_key
                         << " has a prism index out of range; no blind spot "
                            "needs more than 999 prisms.");
        break;
    }
    std::terminate();
  }

  std::map<int, std::string> prisms;
  if (scan.has_unindexed) {
    prisms.emplace(1, FrontBlindSpotPrismNamespace(1));
  }
  for (const int index : scan.indices) {
    if (index < 2) {
      ROS_FATAL_STREAM(nh.getNamespace()
                       << "/" << FrontBlindSpotPrismNamespace(1) << index
                       << " numbers a prism below 2; the unsuffixed block is "
                          "the first prism, so the second is prism2.");
      std::terminate();
    }
    prisms.emplace(index, FrontBlindSpotPrismNamespace(index));
  }
  return prisms;
}

// Half the window width must reach past the 8 m behavior tree lookahead.
constexpr double kDefaultClassMapWindowWidthM = 20.0;
// One voxel past the robot on every side.
constexpr int kMinClassMapWindowWidthVoxels = 2;
// A 100 m window at 0.05 m already reserves an 8 MB mask.
constexpr double kMaxClassMapWindowWidthM = 100.0;

// Unlike bear::lib::ros::LoadOptionalParam, a mistyped value is fatal.
template <typename T>
std::optional<T> LoadStrictOptionalParam(const ros::NodeHandle& nh,
                                         const std::string& key) {
  static_assert(std::is_same_v<T, bool> || std::is_same_v<T, double>,
                "add the type's name to the message below");
  XmlRpc::XmlRpcValue raw;
  if (!nh.getParam(key, raw)) {
    return std::nullopt;
  }
  T value{};
  if (!nh.getParam(key, value)) {
    ROS_FATAL_STREAM(nh.getNamespace()
                     << "/" << key << " must be "
                     << (std::is_same_v<T, bool> ? "a bool" : "a number")
                     << ", got " << raw.toXml());
    std::terminate();
  }
  return value;
}

// Raw read first: a non-integer must stop the layer, not count as unset.
std::optional<int> LoadHitStreakThreshold(const ros::NodeHandle& nh,
                                          const std::string& key,
                                          int lowest_allowed) {
  XmlRpc::XmlRpcValue raw;
  if (!nh.getParam(key, raw)) {
    return std::nullopt;
  }
  if (raw.getType() != XmlRpc::XmlRpcValue::TypeInt) {
    ROS_FATAL_STREAM(nh.getNamespace()
                     << "/" << key << " must be an int, got " << raw.toXml());
    std::terminate();
  }
  const int threshold = static_cast<int>(raw);
  if (threshold < lowest_allowed) {
    ROS_FATAL_STREAM(nh.getNamespace()
                     << "/" << key << " must be >= " << lowest_allowed
                     << ", got " << threshold << ".");
    std::terminate();
  }
  return threshold;
}

std::optional<double> LoadSecondsToBreak(const ros::NodeHandle& hit_streak_nh) {
  const std::optional<double> seconds_to_break =
      LoadStrictOptionalParam<double>(hit_streak_nh, "seconds_to_break");
  if (seconds_to_break &&
      (!std::isfinite(*seconds_to_break) || *seconds_to_break <= 0.0)) {
    ROS_FATAL_STREAM(hit_streak_nh.getNamespace()
                     << "/seconds_to_break must be a positive finite number, "
                        "got "
                     << *seconds_to_break << ".");
    std::terminate();
  }
  return seconds_to_break;
}

std::optional<observation::HitStreakPolicy> LoadHitStreakPolicy(
    const ros::NodeHandle& source_nh) {
  if (!source_nh.hasParam("hit_streak")) {
    return std::nullopt;
  }
  const ros::NodeHandle hit_streak_nh(source_nh, "hit_streak");
  const std::optional<int> misses_to_break = LoadHitStreakThreshold(
      hit_streak_nh, "misses_to_break", /*lowest_allowed=*/1);
  if (!misses_to_break) {
    ROS_FATAL_STREAM(hit_streak_nh.getNamespace()
                     << " has no misses_to_break.");
    std::terminate();
  }
  observation::HitStreakPolicy hit_streak_policy;
  hit_streak_policy.misses_to_break = *misses_to_break;
  if (const std::optional<int> hits_to_create = LoadHitStreakThreshold(
          hit_streak_nh, "hits_to_create", /*lowest_allowed=*/1)) {
    hit_streak_policy.hits_to_create = *hits_to_create;
  }
  if (const std::optional<double> seconds_to_break =
          LoadSecondsToBreak(hit_streak_nh)) {
    hit_streak_policy.seconds_to_break = *seconds_to_break;
  }
  return hit_streak_policy;
}

void LoadVoxelClasses(ros::NodeHandle& nh, VoxelClassTable::Config& config) {
  using bear::lib::ros::LoadRequiredParam;

  // Generic is implicit, so it is never configured.
  for (std::size_t i = 1; i < volume_grid::kVoxelClassCount; ++i) {
    const VoxelClass cls = static_cast<VoxelClass>(i);
    const std::string ns = "voxel_classes/" + volume_grid::ToClassName(cls);
    if (!nh.hasParam(ns)) {
      continue;
    }
    ros::NodeHandle class_nh(nh, ns);

    VoxelClassPolicy policy;
    policy.decay_seconds = LoadRequiredParam<double>(class_nh, "decay");
    policy.priority = LoadRequiredParam<int>(class_nh, "priority");
    policy.publish_class_voxels =
        LoadRequiredParam<bool>(class_nh, "publish_class_voxels");
    policy.publish_class_map =
        LoadStrictOptionalParam<bool>(class_nh, "publish_class_map")
            .value_or(false);
    policy.store_at_z = LoadStrictOptionalParam<double>(class_nh, "store_at_z");

    // Ignoring a leftover confirmation block would turn the gate off.
    if (class_nh.hasParam("confirmation")) {
      ROS_FATAL_STREAM(class_nh.getNamespace()
                       << "/confirmation is no longer read; set "
                          "hits_to_promote on the class and "
                          "hit_streak/misses_to_break on each marking source "
                          "of the class instead.");
      std::terminate();
    }
    policy.hits_to_promote = LoadHitStreakThreshold(class_nh, "hits_to_promote",
                                                    /*lowest_allowed=*/1)
                                 .value_or(1);

    ros::NodeHandle cleared_nh(class_nh, "cleared_by");
    policy.cleared_by_frustums =
        LoadRequiredParam<bool>(cleared_nh, "frustums");
    policy.cleared_by_dynamic_obstacles =
        LoadRequiredParam<bool>(cleared_nh, "dynamic_obstacles");
    policy.cleared_by_footprint_clear =
        LoadRequiredParam<bool>(cleared_nh, "footprint_clear");
    policy.cleared_by_front_blind_spot =
        LoadRequiredParam<bool>(cleared_nh, "front_blind_spot");
    policy.decays_in_inter_sensor_prism =
        LoadRequiredParam<bool>(cleared_nh, "inter_sensor_decay");

    config.rows.push_back({cls, policy});
  }
}

constexpr char kDynamicObjectClearingBlock[] = "dynamic_object_clearing";

struct DynamicObjectClearing {
  std::unique_ptr<DynamicObjectBoxes> boxes;
  std::string topic;
  bool publish_visualization = false;
};

// A missing block warns; a malformed block terminates even with enable false.
DynamicObjectClearing CreateDynamicObjectClearing(ros::NodeHandle& layer_nh,
                                                  bool clears_frustums) {
  if (!layer_nh.hasParam(kDynamicObjectClearingBlock)) {
    ROS_WARN_STREAM(layer_nh.getNamespace()
                    << "/" << kDynamicObjectClearingBlock
                    << " is not set; dynamic object clearing stays off.");
    return {};
  }
  ros::NodeHandle clearing_nh(layer_nh, kDynamicObjectClearingBlock);
  std::optional<DynamicObjectClearingParams> params =
      DynamicObjectClearingParams::Load(clearing_nh);
  if (!params) {
    ROS_FATAL_STREAM(
        "Failed to load "
        << clearing_nh.getNamespace()
        << ": enable (bool), topic (string), past_time_window_s (double), "
           "footprint_margin_m (double) and publish_visualization (bool) are "
           "all required.");
    std::terminate();
  }
  if (params->topic.empty()) {
    ROS_FATAL_STREAM(clearing_nh.getNamespace() << "/topic must not be empty.");
    std::terminate();
  }
  std::unique_ptr<DynamicObjectBoxes> boxes = DynamicObjectBoxes::Create(
      params->tracker, [] { return ros::Time::now(); });
  if (!boxes) {
    ROS_FATAL_STREAM("Invalid " << clearing_nh.getNamespace() << ".");
    std::terminate();
  }
  // A layer that does not clear frustums must not subscribe.
  if (!clears_frustums || !params->enable) {
    return {};
  }
  return {std::move(boxes), std::move(params->topic),
          params->publish_visualization};
}

// The tf filter can still hold frames that reached it before the reset.
void ClearReceivedObservations(tf2_ros::MessageFilterBase& notifier,
                               buffer::MeasurementBuffer& buffer) {
  notifier.clear();
  buffer.Lock();
  buffer.ResetAllMeasurements();
  buffer.Unlock();
}

}  // namespace

/*****************************************************************************/
SpatioTemporalVoxelLayer::SpatioTemporalVoxelLayer(void)
/*****************************************************************************/
{}

/*****************************************************************************/
SpatioTemporalVoxelLayer::~SpatioTemporalVoxelLayer(void)
/*****************************************************************************/
{
  if (_dynamic_reconfigure_server) {
    delete _dynamic_reconfigure_server;
  }
  if (_voxel_grid) {
    delete _voxel_grid;
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::onInitialize(void)
/*****************************************************************************/
{
  ROS_INFO("%s being initialized as SpatioTemporalVoxelLayer!",
           getName().c_str());

  // initialize parameters, grid, and sub/pubs
#ifdef BEAR_COSTMAP_PARENT_NH
  ros::NodeHandle nh(parent_nh_, name_), g_nh, prefix_nh;
#else
  ros::NodeHandle nh("~/" + name_), g_nh, prefix_nh;
#endif

  _global_frame = std::string(layered_costmap_->getGlobalFrameID());

  // source names
  std::string topics_string =
      bear::lib::ros::LoadRequiredParam<std::string>(nh, "observation_sources");
  // timeout in seconds for transforms
  double transform_tolerance =
      bear::lib::ros::LoadRequiredParam<double>(nh, "transform_tolerance");
  // whether to default on
  _enabled = bear::lib::ros::LoadRequiredParam<bool>(nh, "enabled");
  enabled_ = _enabled;  // costmap_2d for some unexplicable reason uses globals
  // publish the voxel grid to visualize
  _publish_voxels =
      bear::lib::ros::LoadRequiredParam<bool>(nh, "publish_voxel_map");
  publish_voxel_map_period_ =
      ros::Duration(bear::lib::ros::LoadRequiredParam<double>(
          nh, "publish_voxel_map_period"));

  // size of each voxel in meters
  _voxel_size = layered_costmap_->getCostmap()->getResolution() *
                bear::lib::ros::LoadRequiredParam<double>(
                    nh, "voxel_size_costmap_resolution_multiplier");
  const double class_map_window_width_m =
      LoadStrictOptionalParam<double>(nh, "class_map_window_width_m")
          .value_or(kDefaultClassMapWindowWidthM);
  const double min_class_map_window_width_m =
      kMinClassMapWindowWidthVoxels * _voxel_size;
  if (!std::isfinite(class_map_window_width_m) ||
      class_map_window_width_m < min_class_map_window_width_m ||
      class_map_window_width_m > kMaxClassMapWindowWidthM) {
    ROS_FATAL_STREAM(nh.getNamespace()
                     << "/class_map_window_width_m is "
                     << class_map_window_width_m << "; it must be at least "
                     << kMinClassMapWindowWidthVoxels << " voxels ("
                     << min_class_map_window_width_m << " m) and at most "
                     << kMaxClassMapWindowWidthM << " m.");
    std::terminate();
  }
  // 1=takes highest in layers, 0=takes current layer
  _combination_method =
      bear::lib::ros::LoadRequiredParam<int>(nh, "combination_method");
  // number of voxels per vertical needed to have obstacle
  _mark_threshold =
      bear::lib::ros::LoadRequiredParam<int>(nh, "mark_threshold");
  // clear under robot footprint
  _update_footprint_enabled =
      bear::lib::ros::LoadRequiredParam<bool>(nh, "update_footprint_enabled");
  // whether reset() function of the costmap interface is enabled. This is
  // helpful for now to remember obstacles in between destinations. Eventually
  // we need to make this smarter.
  _reset_enabled = bear::lib::ros::LoadRequiredParam<bool>(nh, "reset_enabled");

  // keep tabs on unknown space
  bool track_unknown_space =
      bear::lib::ros::LoadOptionalParam<bool>(nh, "track_unknown_space")
          .value_or(layered_costmap_->isTrackingUnknown());
  int decay_model_int =
      bear::lib::ros::LoadRequiredParam<int>(nh, "decay_model");
  _decay_model = static_cast<volume_grid::GlobalDecayModel>(decay_model_int);
  // decay param
  _voxel_decay = bear::lib::ros::LoadRequiredParam<double>(nh, "voxel_decay");

  volume_grid::VoxelClassTable::Config class_config;
  class_config.generic_decay_seconds = _voxel_decay;
  LoadVoxelClasses(nh, class_config);
  std::optional<volume_grid::VoxelClassTable> class_table =
      volume_grid::VoxelClassTable::Create(class_config);
  if (!class_table) {
    ROS_FATAL("Failed to build voxel class table; see voxel_classes errors.");
    std::terminate();
  }
  if (!class_config.rows.empty() && _decay_model != volume_grid::LINEAR &&
      _decay_model != volume_grid::EXPONENTIAL) {
    ROS_WARN(
        "voxel_classes is configured but decay_model is not LINEAR or "
        "EXPONENTIAL; per-class decay durations will be ignored.");
  }

  // Load hardware robot radius for footprint clearing
  _hardware_robot_radius =
      bear::lib::ros::LoadRequiredParam<double>(nh, "hardware_robot_radius");

  // whether to map or navigate
  _mapping_mode = bear::lib::ros::LoadRequiredParam<bool>(nh, "mapping_mode");

  // if mapping, how often to save a map for safety
  double map_save_time =
      bear::lib::ros::LoadOptionalParam<double>(nh, "map_save_duration")
          .value_or(60.0);

  ros::NodeHandle safety_zone_nh(nh, "safety_zone");
  auto safety_zone_config =
      geometry::FootprintFrustum::Config::Load(safety_zone_nh);
  if (!safety_zone_config) {
    ROS_FATAL("Failed to load safety zone footprint frustum configuration.");
    std::terminate();
  }
  auto safety_zone_frustum =
      geometry::FootprintFrustum::Create(*safety_zone_config, safety_zone_nh);
  if (!safety_zone_frustum) {
    ROS_FATAL("Failed to create safety zone footprint frustum.");
    std::terminate();
  }

  std::unique_ptr<geometry::InterSensorDecayPrism> inter_sensor_decay_prism;
  ros::NodeHandle inter_sensor_decay_prism_nh(nh, "inter_sensor_decay_prism");
  if (inter_sensor_decay_prism_nh.hasParam("enable")) {
    auto inter_sensor_decay_prism_config =
        geometry::InterSensorDecayPrism::Config::Load(
            inter_sensor_decay_prism_nh);
    if (!inter_sensor_decay_prism_config) {
      ROS_FATAL("Failed to load inter-sensor decay prism config.");
      std::terminate();
    }
    if (inter_sensor_decay_prism_config->prism_config.enable) {
      inter_sensor_decay_prism = geometry::InterSensorDecayPrism::Create(
          *inter_sensor_decay_prism_config, inter_sensor_decay_prism_nh);
      if (!inter_sensor_decay_prism) {
        ROS_FATAL("Failed to create inter-sensor decay prism.");
        std::terminate();
      }
    }
  }

  // Several prisms can follow a blind spot that one cannot: a prism's sides
  // interpolate linearly between min_z and max_z, so one prism cannot bend
  // where the frustum planes bounding the blind spot cross.
  std::vector<std::unique_ptr<geometry::FootprintClearingPrism>>
      front_blind_spot_clearing_prisms;
  int expected_index = 1;
  for (const auto& [index, prism_ns] : ConfiguredFrontBlindSpotPrisms(nh)) {
    if (index != expected_index) {
      ROS_FATAL_STREAM("Front blind-spot clearing prisms skip "
                       << FrontBlindSpotPrismNamespace(expected_index)
                       << "; they must be numbered consecutively from 1.");
      std::terminate();
    }
    ++expected_index;

    ros::NodeHandle prism_nh(nh, prism_ns);
    if (!prism_nh.hasParam("enable")) {
      ROS_FATAL_STREAM(prism_ns
                       << " has no enable key; a prism that cannot say "
                          "whether it is on would be skipped and leave the "
                          "blind spot it covers marked.");
      std::terminate();
    }
    std::optional<geometry::FootprintClearingPrism::Config> prism_config =
        geometry::FootprintClearingPrism::Config::Load(prism_nh);
    if (!prism_config) {
      ROS_FATAL_STREAM("Failed to load " << prism_ns << " config.");
      std::terminate();
    }
    if (!prism_config->enable) {
      continue;
    }
    std::unique_ptr<geometry::FootprintClearingPrism> prism =
        geometry::FootprintClearingPrism::Create(*prism_config, prism_nh);
    if (!prism) {
      ROS_FATAL_STREAM("Failed to create " << prism_ns << ".");
      std::terminate();
    }
    front_blind_spot_clearing_prisms.push_back(std::move(prism));
  }

  ros::NodeHandle dynamic_obstacle_clearing_nh(nh, "dynamic_obstacle_clearing");
  auto config =
      DynamicObstacleTracker::Config::LoadConfig(dynamic_obstacle_clearing_nh);
  if (!config) {
    ROS_FATAL("Failed to load dynamic obstacle tracker configuration.");
    std::terminate();
  }
  auto dynamic_obstacle_tracker =
      DynamicObstacleTracker::Create(*config, dynamic_obstacle_clearing_nh);
  if (!dynamic_obstacle_tracker) {
    ROS_FATAL("Failed to create dynamic obstacle tracker.");
    std::terminate();
  }

  ros::NodeHandle robot_motion_clearing_nh(nh, "robot_motion_clearing");
  auto rm_config =
      RobotMotionTracker::Config::LoadConfig(robot_motion_clearing_nh);
  if (!rm_config) {
    ROS_FATAL("Failed to load robot motion tracker configuration.");
    std::terminate();
  }
  auto robot_motion_tracker =
      RobotMotionTracker::Create(*rm_config, robot_motion_clearing_nh);
  if (!robot_motion_tracker) {
    ROS_FATAL("Failed to create robot motion tracker.");
    std::terminate();
  }

  DynamicObjectClearing dynamic_object_clearing =
      CreateDynamicObjectClearing(nh, _enabled && !_mapping_mode);
  _dynamic_object_boxes = std::move(dynamic_object_clearing.boxes);
  if (_dynamic_object_boxes && dynamic_object_clearing.publish_visualization) {
    _dynamic_object_visualization_pub =
        ros::NodeHandle(nh, kDynamicObjectClearingBlock)
            .advertise<visualization_msgs::MarkerArray>("visualization", 1);
  }

  if (_mapping_mode) {
    _map_save_duration = ros::Duration(map_save_time);
    _last_map_save_time = ros::Time::now() - _map_save_duration;
  }

  if (track_unknown_space) {
    setDefaultValue(costmap_2d::NO_INFORMATION);
  } else {
    setDefaultValue(costmap_2d::FREE_SPACE);
  }

  _voxel_pub = nh.advertise<sensor_msgs::PointCloud2>("voxel_grid", 1);
  for (const volume_grid::VoxelClassTable::Row& row : class_config.rows) {
    if (!row.policy.publish_class_voxels) {
      continue;
    }
    const std::string topic =
        volume_grid::ToClassName(row.voxel_class) + "_voxel_grid";
    _class_voxel_pubs.push_back(
        {row.voxel_class, nh.advertise<sensor_msgs::PointCloud2>(topic, 1)});
  }
  const bool publishes_class_map =
      std::any_of(class_config.rows.begin(), class_config.rows.end(),
                  [](const volume_grid::VoxelClassTable::Row& row) {
                    return row.policy.publish_class_map;
                  });
  if (publishes_class_map) {
    _class_map_publisher = ClassMapPublisher{
        nh.advertise<bear_msgs::ClassMap>("class_map", 1),
        volume_grid::ClassMapBuilder(_voxel_size, class_map_window_width_m,
                                     *class_table),
        volume_grid::ClassMapColumns{}, bear_msgs::ClassMap{}};
  }
  _blind_spot_pub =
      nh.advertise<visualization_msgs::Marker>("blind_spot_point", 1);
  _grid_saver =
      nh.advertiseService("spatiotemporal_voxel_grid/save_grid",
                          &SpatioTemporalVoxelLayer::SaveGridCallback, this);

  _voxel_grid = new volume_grid::SpatioTemporalVoxelGrid(
      _voxel_size, (double)getDefaultValue(), _decay_model, _voxel_decay,
      _publish_voxels, std::move(safety_zone_frustum),
      std::move(inter_sensor_decay_prism),
      std::move(front_blind_spot_clearing_prisms),
      std::move(dynamic_obstacle_tracker), std::move(robot_motion_tracker),
      class_table);
  matchSize();
  current_ = true;
  _blind_spot_checker = nh.advertiseService(
      "check_blind_spot", &SpatioTemporalVoxelLayer::CheckBlindSpotCallback,
      this);

  _clear_robot_footprint_server =
      nh.advertiseService("clear_robot_footprint",
                          &SpatioTemporalVoxelLayer::ClearRobotFootprint, this);

  _clear_class_voxels_server = nh.advertiseService(
      "clear_class_voxels", &SpatioTemporalVoxelLayer::ClearClassVoxelsCallback,
      this);

  _clear_grid_on_map_change =
      bear::lib::ros::LoadOptionalParam<bool>(nh, "clear_grid_on_map_change")
          .value_or(false);
  const bool clear_grid_on_pose_reset =
      bear::lib::ros::LoadOptionalParam<bool>(nh, "clear_grid_on_pose_reset")
          .value_or(false);
  if (clear_grid_on_pose_reset) {
    const std::string pose_reset_topic =
        bear::lib::ros::LoadOptionalParam<std::string>(nh,
                                                       "pose_reset_notif_topic")
            .value_or("/als_ros/mcl/pose_reset_notif");
    _pose_reset_sub =
        nh.subscribe(pose_reset_topic, 1,
                     &SpatioTemporalVoxelLayer::PoseResetCallback, this);
  }

  const std::string tf_prefix = tf::getPrefixParam(prefix_nh);
  // A layer-level obstacle_range reaches every source, because searchParam
  // walks up the namespace; min_obstacle_range is read per source only.
  if (nh.hasParam("min_obstacle_range")) {
    ROS_FATAL_STREAM(nh.getNamespace()
                     << "/min_obstacle_range governs nothing; the gate is per "
                        "source, so set it under each of: "
                     << topics_string << ".");
    std::terminate();
  }
  std::stringstream ss(topics_string);
  std::string source;

  std::vector<FrustumFactoryFactory::FrustumFactory> frustum_factories;
  while (ss >> source) {
    ros::NodeHandle source_node(nh, source);

    // get the parameters for the specific topic
    double observation_keep_time, expected_update_rate;
    double decay_acceleration;
    std::string topic, sensor_frame, data_type, filter_str;
    bool inf_is_valid, clearing, marking, clear_after_reading, enabled;

    topic =
        bear::lib::ros::LoadRequiredParam<std::string>(source_node, "topic");
    sensor_frame = bear::lib::ros::LoadRequiredParam<std::string>(
        source_node, "sensor_frame");
    observation_keep_time = bear::lib::ros::LoadRequiredParam<double>(
        source_node, "observation_persistence");
    expected_update_rate = bear::lib::ros::LoadRequiredParam<double>(
        source_node, "expected_update_rate");
    data_type = bear::lib::ros::LoadRequiredParam<std::string>(source_node,
                                                               "data_type");
    inf_is_valid =
        bear::lib::ros::LoadRequiredParam<bool>(source_node, "inf_is_valid");

    clearing = bear::lib::ros::LoadRequiredParam<bool>(source_node, "clearing");
    marking = bear::lib::ros::LoadRequiredParam<bool>(source_node, "marking");

    ros::NodeHandle frustrum_nh(source_node, "frustrum");
    auto frustrum_factory =
        FrustumFactoryFactory::CreateFrustumFactory(frustrum_nh);
    if (!frustrum_factory) {
      ROS_FATAL("Failed to create frustum factory for source: %s",
                source.c_str());
      std::terminate();
    }
    frustum_factories.push_back(frustrum_factory);

    // acceleration scales the model's decay in presence of readings
    decay_acceleration = bear::lib::ros::LoadRequiredParam<double>(
        source_node, "decay_acceleration");

    // clears measurement buffer after reading values from it
    clear_after_reading = bear::lib::ros::LoadRequiredParam<bool>(
        source_node, "clear_after_reading");
    // Whether the frustum is enabled on startup. Can be toggled with service
    enabled = bear::lib::ros::LoadRequiredParam<bool>(source_node, "enabled");

    // Apply a PCL filter (Approximate VoxeGrid or PassThrough) or skip
    ros::NodeHandle filter_nh(source_node, "filter");
    std::unique_ptr<Filter> filter = FilterFactory::CreateFilter(filter_nh);
    if (!filter) {
      ROS_FATAL("Failed to create filter of type: %s", filter_str.c_str());
      std::terminate();
    }

    if (!sensor_frame.empty()) {
      sensor_frame = tf::resolve(tf_prefix, sensor_frame);
    }

    if (!(data_type == "PointCloud2" || data_type == "LaserScan")) {
      throw std::runtime_error(
          "Only topics that use pointclouds or laser scans are supported.");
    }

    std::string obstacle_range_param_name;
    double obstacle_range = 3.0;
    if (source_node.searchParam("obstacle_range", obstacle_range_param_name)) {
      source_node.getParam(obstacle_range_param_name, obstacle_range);
    }
    const std::optional<double> configured_min_obstacle_range =
        LoadStrictOptionalParam<double>(source_node, "min_obstacle_range");
    const double min_obstacle_range =
        configured_min_obstacle_range.value_or(0.0);
    if (!marking) {
      if (configured_min_obstacle_range.has_value()) {
        ROS_WARN_STREAM("Source '"
                        << source
                        << "': min_obstacle_range is set on a clearing-only "
                           "source, where it has no effect.");
      }
    } else if (!std::isfinite(min_obstacle_range) || min_obstacle_range < 0.0 ||
               min_obstacle_range >= obstacle_range) {
      ROS_FATAL_STREAM("Source '" << source << "': min_obstacle_range "
                                  << min_obstacle_range
                                  << " must be >= 0 and below obstacle_range "
                                  << obstacle_range << ".");
      std::terminate();
    }

    // A clearing source only clears voxels of its own class.
    const std::string voxel_class_str =
        bear::lib::ros::LoadOptionalParam<std::string>(source_node,
                                                       "voxel_class")
            .value_or("generic");
    const std::optional<volume_grid::VoxelClass> voxel_class =
        volume_grid::ParseVoxelClass(voxel_class_str);
    if (!voxel_class || !class_table->IsConfigured(*voxel_class)) {
      ROS_FATAL_STREAM("Source '" << source << "': voxel_class '"
                                  << voxel_class_str
                                  << "' must be 'generic' or a configured "
                                     "class.");
      std::terminate();
    }

    const int class_hits_to_promote =
        class_table->GetPolicy(*voxel_class).hits_to_promote;
    const std::optional<observation::HitStreakPolicy>
        configured_hit_streak_policy = LoadHitStreakPolicy(source_node);
    const observation::HitStreakPolicy hit_streak_policy =
        configured_hit_streak_policy.value_or(observation::HitStreakPolicy{});
    const bool is_hit_streak_gated =
        marking &&
        (observation::IsCreationGated(hit_streak_policy) ||
         volume_grid::IsPromotionGated(class_table->GetPolicy(*voxel_class)));
    if (is_hit_streak_gated && !configured_hit_streak_policy) {
      ROS_FATAL_STREAM("Source '" << source
                                  << "': hit_streak/misses_to_break is "
                                     "required because class '"
                                  << voxel_class_str << "' promotes after "
                                  << class_hits_to_promote << " hits.");
      std::terminate();
    }
    if (configured_hit_streak_policy && !is_hit_streak_gated) {
      ROS_WARN_STREAM("Source '" << source
                                 << "': hit_streak is unused unless the source "
                                    "marks and either hits_to_create or the "
                                    "class's hits_to_promote exceeds 1.");
    }
    const std::size_t source_index = _observation_buffers.size();

    // create an observation buffer
    _observation_buffers.push_back(boost::shared_ptr<buffer::MeasurementBuffer>(
        new buffer::MeasurementBuffer(
            topic, source, observation_keep_time, expected_update_rate,
            obstacle_range, min_obstacle_range, tf_buffer_, _global_frame,
            sensor_frame, transform_tolerance, decay_acceleration, marking,
            clearing, *voxel_class, source_index, hit_streak_policy,
            _voxel_size, std::move(filter), enabled, clear_after_reading,
            frustrum_factory)));

    // Add buffer to marking observation buffers
    if (marking == true) {
      _marking_buffers.push_back(_observation_buffers.back());
    }

    // Add buffer to clearing observation buffers
    if (clearing == true) {
      _clearing_buffers.push_back(_observation_buffers.back());
    }

    // create a callback for the topic
    if (data_type == "LaserScan") {
      boost::shared_ptr<message_filters::Subscriber<sensor_msgs::LaserScan>>
          sub(new message_filters::Subscriber<sensor_msgs::LaserScan>(
              g_nh, topic, 50));
      _observation_subscribers.push_back(sub);

      boost::shared_ptr<tf2_ros::MessageFilter<sensor_msgs::LaserScan>> filter(
          new tf2_ros::MessageFilter<sensor_msgs::LaserScan>(
              *sub, tf_buffer_, _global_frame, 50, 0));

      if (inf_is_valid) {
        filter->registerCallback(
            boost::bind(&SpatioTemporalVoxelLayer::LaserScanValidInfCallback,
                        this, _1, _observation_buffers.back()));
      } else {
        filter->registerCallback(
            boost::bind(&SpatioTemporalVoxelLayer::LaserScanCallback, this, _1,
                        _observation_buffers.back()));
      }

      _observation_subscribers.push_back(sub);
      _observation_notifiers.push_back(filter);

      _observation_notifiers.back()->setTolerance(ros::Duration(0.05));
    }

    else if (data_type == "PointCloud2") {
      auto sub = boost::make_shared<
          message_filters::Subscriber<sensor_msgs::PointCloud2>>(g_nh, topic,
                                                                 50);
      _observation_subscribers.push_back(sub);

      auto filter =
          boost::make_shared<tf2_ros::MessageFilter<sensor_msgs::PointCloud2>>(
              *sub, tf_buffer_, _global_frame, 50, g_nh);

      filter->registerCallback(
          boost::bind(&SpatioTemporalVoxelLayer::PointCloud2Callback, this, _1,
                      _observation_buffers.back()));

      _observation_notifiers.push_back(filter);
    }

    ros::ServiceServer server;
    boost::function<bool(std_srvs::SetBool::Request&,
                         std_srvs::SetBool::Response&)>
        serv_callback;

    serv_callback = boost::bind(
        &SpatioTemporalVoxelLayer::BufferEnablerCallback, this, _1, _2,
        _observation_buffers.back(), _observation_subscribers.back(),
        _observation_notifiers.back(), source_index, is_hit_streak_gated);

    if (is_hit_streak_gated) {
      _hit_streak_gated_sources.push_back(
          {_observation_buffers.back(), _observation_notifiers.back()});
    }

    std::string toggle_topic = source + "/toggle_enabled";
    server = nh.advertiseService(toggle_topic, serv_callback);

    _buffer_enabler_servers.push_back(server);

    if (sensor_frame != "") {
      std::vector<std::string> target_frames;
      target_frames.reserve(2);
      target_frames.push_back(_global_frame);
      target_frames.push_back(sensor_frame);
      _observation_notifiers.back()->setTargetFrames(target_frames);
    }
  }

  // Setup dynamic obstacle tracker
  auto sub = boost::make_shared<
      message_filters::Subscriber<obstacle_detector::Obstacles>>(
      g_nh, "/obstacle_detector/obstacles", 50);
  _observation_subscribers.push_back(sub);
  auto filter =
      boost::make_shared<tf2_ros::MessageFilter<obstacle_detector::Obstacles>>(
          *sub, tf_buffer_, _global_frame, 50, g_nh);
  filter->registerCallback(
      boost::bind(&SpatioTemporalVoxelLayer::ObstaclesCallback, this, _1));
  _observation_notifiers.push_back(filter);

  // Setup robot motion tracker — positions are already in the map frame so no
  // TF filter is needed.
  std::string robot_motion_topic =
      bear::lib::ros::LoadRequiredParam<std::string>(robot_motion_clearing_nh,
                                                     "topic");
  auto rm_sub = boost::make_shared<
      message_filters::Subscriber<multi_robot_public::RobotMotions>>(
      g_nh, robot_motion_topic, 50);
  rm_sub->registerCallback(
      boost::bind(&SpatioTemporalVoxelLayer::RobotMotionCallback, this, _1));
  _observation_subscribers.push_back(rm_sub);

  // No TF filter: DynamicObjectCallback drops a list outside _global_frame.
  // A dropped list leaves a gap between the boxes of a fast object.
  if (_dynamic_object_boxes) {
    constexpr uint32_t kDynamicObjectQueueSize = 10;
    auto dynamic_object_sub =
        boost::make_shared<message_filters::Subscriber<bear_msgs::ObjectList>>(
            g_nh, dynamic_object_clearing.topic, kDynamicObjectQueueSize);
    dynamic_object_sub->registerCallback(boost::bind(
        &SpatioTemporalVoxelLayer::DynamicObjectCallback, this, _1));
    _observation_subscribers.push_back(dynamic_object_sub);
  }

  // Dynamic reconfigure
  // TODO: @benenati RN-1794 Update dynamic reconfigure to work with new changes
  // dynamic_reconfigure::Server<dynamicReconfigureType>::CallbackType f;
  // f = boost::bind(&SpatioTemporalVoxelLayer::DynamicReconfigureCallback,
  // this,
  //                 _1, _2);
  // _dynamic_reconfigure_server = new dynamicReconfigureServerType(nh);
  // _dynamic_reconfigure_server->setCallback(f);

  ROS_INFO("%s initialization complete!", getName().c_str());
}

bool SpatioTemporalVoxelLayer::ClearRobotFootprint(
    std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& resp) {
  boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);

  _voxel_grid->ClearCircularArea(_robot_x, _robot_y, _hardware_robot_radius);

  resp.success = true;
  resp.message = "Cleared robot footprint";
  return true;
}

void SpatioTemporalVoxelLayer::ObstaclesCallback(
    const obstacle_detector::ObstaclesConstPtr& msg) {
  // Technically we need to convert the locations to the correct frame but
  // they're already in "map"
  std::scoped_lock lock(_dynamic_obstacle_lock);
  for (const auto& cluster : msg->clusters) {
    DynamicObstacleReading& reading = _dynamic_obstacle_readings.emplace_back();
    reading.tracker_id_ = cluster.tracker_id;
    reading.center_[0] = cluster.center.x;
    reading.center_[1] = cluster.center.y;
    reading.radius_ = cluster.radius;
    reading.velocity_[0] = cluster.velocity.x;
    reading.velocity_[1] = cluster.velocity.y;
    reading.time_ = cluster.header.stamp;
    reading.model_infos_ = cluster.model_infos;

    // Generate extended polygons for the dynamic obstacle
    for (const auto& polygon : cluster.extended_polygons) {
      DynamicObstacleReading::Polygon& extended_polygon =
          reading.extended_polygons_.emplace_back();
      for (const geometry_msgs::Point32& point : polygon.points) {
        extended_polygon.outer().emplace_back(point.x, point.y);
      }
    }
  }
}

bool SpatioTemporalVoxelLayer::GetDynamicObstacleReadings(
    std::vector<DynamicObstacleReading>& dynamic_obstacle_readings)
/*****************************************************************************/
{
  // get dynamic obstacle readings
  bool current = true;
  ROS_WARN_THROTTLE(10, "Getting dynamic obstacle readings: Size: %i",
                    _dynamic_obstacle_readings.size());

  std::scoped_lock lock(_dynamic_obstacle_lock);
  dynamic_obstacle_readings = _dynamic_obstacle_readings;
  _dynamic_obstacle_readings.clear();
  return current;
}

void SpatioTemporalVoxelLayer::RobotMotionCallback(
    const multi_robot_public::RobotMotionsConstPtr& msg) {
  std::scoped_lock lock(_robot_motion_lock);
  for (const auto& robot : msg->robot_list) {
    if (auto reading = ToRobotMotionReading(robot)) {
      _robot_motion_readings.push_back(std::move(*reading));
    }
  }
}

bool SpatioTemporalVoxelLayer::GetRobotMotionReadings(
    std::vector<RobotMotionReading>& robot_motion_readings) {
  std::scoped_lock lock(_robot_motion_lock);
  robot_motion_readings = _robot_motion_readings;
  _robot_motion_readings.clear();
  return true;
}

void SpatioTemporalVoxelLayer::DynamicObjectCallback(
    const bear_msgs::ObjectListConstPtr& msg) {
  if (msg->header.frame_id != _global_frame) {
    ROS_WARN_THROTTLE(5.0,
                      "dynamic_object_clearing: dropped an object list in "
                      "frame '%s'; expected the global frame '%s'.",
                      msg->header.frame_id.c_str(), _global_frame.c_str());
    return;
  }
  const DynamicObjectBoxes::AddObjectListResult result =
      _dynamic_object_boxes->AddObjectList(*msg);
  switch (result.outcome) {
    case DynamicObjectBoxes::ListOutcome::kAdded:
      break;
    case DynamicObjectBoxes::ListOutcome::kDetectedBeforeReset:
      ROS_WARN_THROTTLE(5.0,
                        "dynamic_object_clearing: dropped an object list "
                        "detected at %.3f, before the last grid reset or "
                        "clock jump back.",
                        msg->header.stamp.toSec());
      return;
    case DynamicObjectBoxes::ListOutcome::kStampedAheadOfClock:
      ROS_WARN_THROTTLE(5.0,
                        "dynamic_object_clearing: dropped an object list "
                        "stamped %.3f, more than %.1f s after the layer clock "
                        "%.3f.",
                        msg->header.stamp.toSec(),
                        DynamicObjectBoxes::kMaxStampAheadOfClockS,
                        ros::Time::now().toSec());
      return;
    case DynamicObjectBoxes::ListOutcome::kStampedBeforeTimeWindow:
      ROS_WARN_THROTTLE(5.0,
                        "dynamic_object_clearing: dropped an object list "
                        "stamped %.3f, more than the %.2f s time window before "
                        "the layer clock %.3f.",
                        msg->header.stamp.toSec(),
                        _dynamic_object_boxes->past_time_window_s(),
                        ros::Time::now().toSec());
      return;
  }
  if (result.skipped_object_count > 0) {
    ROS_WARN_THROTTLE(5.0,
                      "dynamic_object_clearing: skipped %d objects of one list "
                      "that are not dynamic, have an invalid or non-finite "
                      "pose or a zero quaternion, or have a side that is not "
                      "finite and positive.",
                      result.skipped_object_count);
  }
}

FootprintsByObjectId SpatioTemporalVoxelLayer::UpdateDynamicObjectFootprints() {
  if (!_dynamic_object_boxes) {
    return {};
  }
  FootprintsByObjectId footprints_by_object_id =
      _dynamic_object_boxes->UpdateAndGetFootprints();
  if (_dynamic_object_visualization_pub &&
      _dynamic_object_visualization_pub.getNumSubscribers() > 0) {
    _dynamic_object_visualization_pub.publish(ToFootprintMarkers(
        footprints_by_object_id, _global_frame, ros::Time::now()));
  }
  return footprints_by_object_id;
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::LaserScanCallback(
    const sensor_msgs::LaserScanConstPtr& message,
    const boost::shared_ptr<buffer::MeasurementBuffer>& buffer)
/*****************************************************************************/
{
  // laser scan where infinity is invalid callback function
  sensor_msgs::PointCloud2 cloud;
  cloud.header = message->header;
  try {
    _laser_projector.transformLaserScanToPointCloud(
        message->header.frame_id, *message, cloud, tf_buffer_);
  } catch (tf::TransformException& ex) {
    ROS_WARN("TF returned a transform exception to frame %s: %s",
             _global_frame.c_str(), ex.what());
    _laser_projector.projectLaser(*message, cloud);
  }
  // buffer the point cloud
  buffer->Lock();
  buffer->BufferROSCloud(cloud);
  buffer->Unlock();
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::LaserScanValidInfCallback(
    const sensor_msgs::LaserScanConstPtr& raw_message,
    const boost::shared_ptr<buffer::MeasurementBuffer>& buffer)
/*****************************************************************************/
{
  // Filter infinity to max_range
  float epsilon = 0.0001;
  sensor_msgs::LaserScan message = *raw_message;
  for (size_t i = 0; i < message.ranges.size(); i++) {
    float range = message.ranges[i];
    if (!std::isfinite(range) && range > 0) {
      message.ranges[i] = message.range_max - epsilon;
    }
  }
  sensor_msgs::PointCloud2 cloud;
  cloud.header = message.header;
  try {
    _laser_projector.transformLaserScanToPointCloud(message.header.frame_id,
                                                    message, cloud, tf_buffer_);
  } catch (tf::TransformException& ex) {
    ROS_WARN("TF returned a transform exception to frame %s: %s",
             _global_frame.c_str(), ex.what());
    _laser_projector.projectLaser(message, cloud);
  }
  // buffer the point cloud
  buffer->Lock();
  buffer->BufferROSCloud(cloud);
  buffer->Unlock();
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::PointCloud2Callback(
    const sensor_msgs::PointCloud2ConstPtr& message,
    const boost::shared_ptr<buffer::MeasurementBuffer>& buffer)
/*****************************************************************************/
{
  // buffer the point cloud
  buffer->Lock();
  buffer->BufferROSCloud(*message);
  buffer->Unlock();
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::BufferEnablerCallback(
    std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response,
    boost::shared_ptr<buffer::MeasurementBuffer>& buffer,
    boost::shared_ptr<message_filters::SubscriberBase>& subcriber,
    boost::shared_ptr<tf2_ros::MessageFilterBase>& notifier,
    std::size_t source_index, bool is_hit_streak_gated)
/*****************************************************************************/
{
  buffer->Lock();
  const bool is_disabling_source = buffer->IsEnabled() && !request.data;
  if (buffer->IsEnabled() != request.data) {
    buffer->SetEnabled(request.data);
    if (request.data) {
      subcriber->subscribe();
      buffer->ResetLastUpdatedTime();
      response.message = "Enabling sensor";
    } else if (subcriber) {
      subcriber->unsubscribe();
      response.message = "Disabling sensor";
    }
  } else {
    response.message = "Sensor already in the required state doing nothing";
  }
  buffer->Unlock();
  if (is_disabling_source && is_hit_streak_gated) {
    // A hit streak must not span the period the source is disabled.
    // Held so an update cannot mark a reading copied out before the reset.
    boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);
    ClearReceivedObservations(*notifier, *buffer);
    _voxel_grid->EraseHitStreaksOfSource(source_index);
  }
  response.success = true;
  return response.success;
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::GetMarkingObservations(
    std::vector<observation::MeasurementReading>& marking_observations) const
/*****************************************************************************/
{
  // get marking observations and static marked areas
  bool current = true;

  for (unsigned int i = 0; i != _marking_buffers.size(); ++i) {
    _marking_buffers[i]->Lock();
    _marking_buffers[i]->GetMarkingReadings(marking_observations);
    current = _marking_buffers[i]->UpdatedAtExpectedRate();
    _marking_buffers[i]->Unlock();
  }
  marking_observations.insert(marking_observations.end(),
                              _static_observations.begin(),
                              _static_observations.end());
  return current;
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::GetClearingObservations(
    std::vector<observation::MeasurementReading>& clearing_observations) const
/*****************************************************************************/
{
  // get clearing observations
  bool current = true;
  for (unsigned int i = 0; i != _clearing_buffers.size(); ++i) {
    _clearing_buffers[i]->Lock();
    _clearing_buffers[i]->GetReadings(clearing_observations);
    current = _clearing_buffers[i]->UpdatedAtExpectedRate();
    _clearing_buffers[i]->Unlock();
  }
  return current;
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::ObservationsResetAfterReading() const
/*****************************************************************************/
{
  for (unsigned int i = 0; i != _clearing_buffers.size(); ++i) {
    _clearing_buffers[i]->Lock();
    if (_clearing_buffers[i]->ClearAfterReading()) {
      _clearing_buffers[i]->ResetAllMeasurements();
    }
    _clearing_buffers[i]->Unlock();
  }

  for (unsigned int i = 0; i != _marking_buffers.size(); ++i) {
    _marking_buffers[i]->Lock();
    if (_marking_buffers[i]->ClearAfterReading()) {
      _marking_buffers[i]->ResetAllMeasurements();
    }
    _marking_buffers[i]->Unlock();
  }
  return;
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::updateFootprint(double robot_x, double robot_y,
                                               double robot_yaw, double* min_x,
                                               double* min_y, double* max_x,
                                               double* max_y)
/*****************************************************************************/
{
  _robot_x = robot_x;
  _robot_y = robot_y;
  _robot_yaw = robot_yaw;

  // updates layer costmap to include footprint for clearing in voxel grid
  if (!_update_footprint_enabled) {
    return false;
  }
  costmap_2d::transformFootprint(robot_x, robot_y, robot_yaw, getFootprint(),
                                 _transformed_footprint);
  for (unsigned int i = 0; i < _transformed_footprint.size(); i++) {
    touch(_transformed_footprint[i].x, _transformed_footprint[i].y, min_x,
          min_y, max_x, max_y);
  }
  return true;
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::activate(void)
/*****************************************************************************/
{
  // subscribe and place info in buffers from sensor sources
  ROS_INFO("%s was activated.", getName().c_str());

  // A hit streak must not span the period the layer was inactive.
  {
    boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);
    for (const HitStreakGatedSource& source : _hit_streak_gated_sources) {
      ClearReceivedObservations(*source.notifier, *source.buffer);
    }
    _voxel_grid->EraseAllHitStreaks();
  }

  observation_subscribers_iter sub_it = _observation_subscribers.begin();
  for (sub_it; sub_it != _observation_subscribers.end(); ++sub_it) {
    (*sub_it)->subscribe();
  }
  observation_buffers_iter buf_it = _observation_buffers.begin();
  for (buf_it; buf_it != _observation_buffers.end(); ++buf_it) {
    (*buf_it)->ResetLastUpdatedTime();
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::deactivate(void)
/*****************************************************************************/
{
  // unsubscribe from all sensor sources
  ROS_INFO("%s was deactivated.", getName().c_str());
  observation_subscribers_iter sub_it = _observation_subscribers.begin();
  for (sub_it; sub_it != _observation_subscribers.end(); ++sub_it) {
    if (*sub_it != NULL) {
      (*sub_it)->unsubscribe();
    }
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::activateByMapChange(void)
/*****************************************************************************/
{
  if (_clear_grid_on_map_change) {
    ROS_INFO("Clearing the voxel grid in %s: the map changed.",
             getName().c_str());
    ResetGridAndReadings();
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::PoseResetCallback(
    const std_msgs::String::ConstPtr&)
/*****************************************************************************/
{
  ROS_INFO("Clearing the voxel grid in %s: the pose was reset.",
           getName().c_str());
  ResetGridAndReadings();
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::ResetGridAndReadings(void)
/*****************************************************************************/
{
  boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);
  ResetGrid();

  // Buffered readings hold global-frame positions from the old pose.
  for (unsigned int i = 0; i != _observation_buffers.size(); ++i) {
    _observation_buffers[i]->Lock();
    _observation_buffers[i]->ResetAllMeasurements();
    _observation_buffers[i]->Unlock();
  }

  AddWholeLayerToExtraBounds();
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::AddWholeLayerToExtraBounds(void)
/*****************************************************************************/
{
  addExtraBounds(getOriginX(), getOriginY(), getOriginX() + getSizeInMetersX(),
                 getOriginY() + getSizeInMetersY());
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::reset(void)
/*****************************************************************************/
{
  if (!_reset_enabled) {
    return;
  }
  ResetLayer();
}

void SpatioTemporalVoxelLayer::ResetLayer() {
  boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);
  // reset layer
  Costmap2D::resetMaps();
  this->ResetGrid();
  current_ = true;
  observation_buffers_iter it = _observation_buffers.begin();
  for (it; it != _observation_buffers.end(); ++it) {
    (*it)->ResetLastUpdatedTime();
  }
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::AddStaticObservations(
    const observation::MeasurementReading& obs)
/*****************************************************************************/
{
  // observations to always be added to the map each update cycle not marked
  ROS_INFO("%s: Adding static observation to map.", getName().c_str());

  try {
    _static_observations.push_back(obs);
    return true;
  } catch (...) {
    ROS_WARN("Could not add static observations to voxel layer");
    return false;
  }
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::RemoveStaticObservations(void)
/*****************************************************************************/
{
  // kill all static observations added to each update cycle
  ROS_INFO("%s: Removing static observations to map.", getName().c_str());

  try {
    _static_observations.clear();
    return true;
  } catch (...) {
    ROS_WARN("Couldn't remove static observations from %s.", getName().c_str());
    return false;
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::DynamicReconfigureCallback(
    SpatioTemporalVoxelLayerConfig& config, uint32_t level)
/*****************************************************************************/
{
  // TODO: @benenati Update dynamic reconfigure to work with new changes.
  // Currently
  //  this is disabled to be able to ship MVP.
  //  boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);

  // _enabled = config.enabled;
  // _combination_method = config.combination_method;
  // _mark_threshold = config.mark_threshold;
  // _update_footprint_enabled = config.update_footprint_enabled;
  // _mapping_mode = config.mapping_mode;
  // _map_save_duration = ros::Duration(config.map_save_duration);

  // if (level >= 1)  // update grid
  // {
  //   auto default_value = (config.track_unknown_space)
  //                            ? costmap_2d::NO_INFORMATION
  //                            : costmap_2d::FREE_SPACE;
  //   setDefaultValue(default_value);
  //   _voxel_size = config.voxel_size_costmap_resolution_multiplier *
  //                 layered_costmap_->getCostmap()->getResolution();
  //   _voxel_decay = config.voxel_decay;
  //   _decay_model =
  //       static_cast<volume_grid::GlobalDecayModel>(config.decay_model);
  //   _publish_voxels = config.publish_voxel_map;

  //   delete _voxel_grid;
  //   _voxel_grid = new volume_grid::SpatioTemporalVoxelGrid(
  //       _voxel_size, static_cast<double>(getDefaultValue()), _decay_model,
  //       _voxel_decay, _publish_voxels, nullptr, nullptr);
  // }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::ResetGrid(void)
/*****************************************************************************/
{
  if (!_voxel_grid->ResetGrid()) {
    ROS_WARN("Did not clear level set in %s!", getName().c_str());
  }
  if (_dynamic_object_boxes) {
    _dynamic_object_boxes->Reset();
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::matchSize(void)
/*****************************************************************************/
{
  // match the master costmap size, volume_grid maintains full w/ expiration.
  CostmapLayer::matchSize();
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::updateCosts(costmap_2d::Costmap2D& master_grid,
                                           int min_i, int min_j, int max_i,
                                           int max_j)
/*****************************************************************************/
{
  // update costs in master_grid with costmap_
  if (!_enabled) {
    return;
  }

  if (_update_footprint_enabled) {
    setConvexPolygonCost(_transformed_footprint, costmap_2d::FREE_SPACE);
  }

  switch (_combination_method) {
    case 0:
      updateWithOverwrite(master_grid, min_i, min_j, max_i, max_j);
    case 1:
      updateWithMax(master_grid, min_i, min_j, max_i, max_j);
    default:
      break;
  }
  return;
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::UpdateROSCostmap(
    double* min_x, double* min_y, double* max_x, double* max_y,
    std::unordered_set<volume_grid::occupany_cell>& cleared_cells)
/*****************************************************************************/
{
  // grabs map of occupied cells from grid and adds to costmap_
  Costmap2D::resetMaps();

  std::unordered_map<volume_grid::occupany_cell, uint>::iterator it;
  for (it = _voxel_grid->GetFlattenedCostmap()->begin();
       it != _voxel_grid->GetFlattenedCostmap()->end(); ++it) {
    uint map_x, map_y;
    if (it->second >= _mark_threshold &&
        worldToMap(it->first.x, it->first.y, map_x, map_y)) {
      costmap_[getIndex(map_x, map_y)] = costmap_2d::LETHAL_OBSTACLE;
      touch(it->first.x, it->first.y, min_x, min_y, max_x, max_y);
    }
  }

  std::unordered_set<volume_grid::occupany_cell>::iterator cell;
  for (cell = cleared_cells.begin(); cell != cleared_cells.end(); ++cell) {
    touch(cell->x, cell->y, min_x, min_y, max_x, max_y);
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::updateBounds(double robot_x, double robot_y,
                                            double robot_yaw, double* min_x,
                                            double* min_y, double* max_x,
                                            double* max_y)
/*****************************************************************************/
{
  // grabs new max bounds for the costmap
  if (!_enabled) {
    return;
  }

  boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);

  // Steve's Note June 22, 2018
  // I dislike this necessity, I can't remove the master grid's knowledge about
  // STVL on the fly so I have play games with the API even though this isn't
  // really a rolling plugin implementation. It works, but isn't ideal.
  if (layered_costmap_->isRolling()) {
    updateOrigin(robot_x - static_cast<double>(getSizeInMetersX()) / 2,
                 robot_y - static_cast<double>(getSizeInMetersY()) / 2);
  }

  useExtraBounds(min_x, min_y, max_x, max_y);
  _voxel_grid->SetRobotPose(robot_x, robot_y, robot_yaw);
  // Mapping mode skips the decay pass that records the columns.
  const bool wants_class_map =
      !_mapping_mode && _class_map_publisher &&
      _class_map_publisher->publisher.getNumSubscribers() > 0;
  _voxel_grid->SetClassMapRecording(wants_class_map);

  bool current = true;
  std::vector<observation::MeasurementReading> marking_observations,
      clearing_observations;
  std::vector<DynamicObstacleReading> dynamic_obstacle_readings;
  std::vector<RobotMotionReading> robot_motion_readings;
  current = GetMarkingObservations(marking_observations) && current;
  current = GetClearingObservations(clearing_observations) && current;
  current = GetDynamicObstacleReadings(dynamic_obstacle_readings) && current;
  current = GetRobotMotionReadings(robot_motion_readings) && current;
  ObservationsResetAfterReading();
  current_ = current;

  std::unordered_set<volume_grid::occupany_cell> cleared_cells;

  // navigation mode: clear observations, mapping mode: save maps and publish
  if (!_mapping_mode) {
    _voxel_grid->ClearFrustums(
        clearing_observations, cleared_cells, dynamic_obstacle_readings,
        robot_motion_readings,
        ToClearingFrustums(UpdateDynamicObjectFootprints()));
  } else if (ros::Time::now() - _last_map_save_time > _map_save_duration) {
    _last_map_save_time = ros::Time::now();
    time_t rawtime;
    struct tm* timeinfo;
    char time_buffer[100];
    time(&rawtime);
    timeinfo = localtime(&rawtime);
    strftime(time_buffer, 100, "%F-%r", timeinfo);

    spatio_temporal_voxel_layer::SaveGrid srv;
    srv.request.file_name.data = time_buffer;
    SaveGridCallback(srv.request, srv.response);
  }

  // mark observations
  _voxel_grid->Mark(marking_observations);

  // update the ROS Layered Costmap
  UpdateROSCostmap(min_x, min_y, max_x, max_y, cleared_cells);

  if (wants_class_map) {
    _voxel_grid->TakeClassMap(&_class_map_publisher->columns);
  }

  // publish point cloud in navigation mode
  bool is_time_limit_reached =
      ros::Time::now() > last_publish_time_ + publish_voxel_map_period_;
  if (!_mapping_mode && is_time_limit_reached) {
    last_publish_time_ = ros::Time::now();
    if (_publish_voxels) {
      sensor_msgs::PointCloud2::Ptr pc2(new sensor_msgs::PointCloud2());
      _voxel_grid->GetAllVoxelsPointCloud(pc2);
      pc2->header.frame_id = _global_frame;
      pc2->header.stamp = ros::Time::now();
      _voxel_pub.publish(*pc2);
    }
    PublishClassVoxelGrids();
  }

  // update footprint
  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);

  // Not throttled by publish_voxel_map_period; subscribers need every update.
  if (wants_class_map) {
    PublishClassMap(robot_x, robot_y);
  }
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::SaveGridCallback(
    spatio_temporal_voxel_layer::SaveGrid::Request& req,
    spatio_temporal_voxel_layer::SaveGrid::Response& resp)
/*****************************************************************************/
{
  boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);
  double map_size_bytes;

  if (_voxel_grid->SaveGrid(req.file_name.data, map_size_bytes)) {
    ROS_INFO(
        "SpatioTemporalVoxelGrid: Saved %s grid! Has memory footprint of %f "
        "bytes.",
        req.file_name.data.c_str(), map_size_bytes);
    resp.map_size_bytes = map_size_bytes;
    resp.status = true;
    return true;
  }

  ROS_WARN("SpatioTemporalVoxelGrid: Failed to save grid.");
  resp.status = false;
  return false;
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::ClearClassVoxelsCallback(
    bear_msgs::ClearClassVoxels::Request& req,
    bear_msgs::ClearClassVoxels::Response& resp)
/*****************************************************************************/
{
  resp.success = false;
  resp.cleared_voxels = 0;

  const std::optional<volume_grid::VoxelClass> voxel_class =
      volume_grid::ParseVoxelClass(req.class_name);
  if (!voxel_class) {
    resp.message = "Unknown voxel class '" + req.class_name + "'.";
    ROS_WARN_STREAM("clear_class_voxels rejected. " << resp.message);
    return true;
  }
  if (*voxel_class == volume_grid::VoxelClass::kGeneric) {
    resp.message = "Generic voxels carry no class and cannot be cleared here.";
    ROS_WARN_STREAM("clear_class_voxels rejected. " << resp.message);
    return true;
  }
  if (_voxel_grid == nullptr) {
    resp.message = "The voxel grid is not initialized.";
    ROS_WARN_STREAM("clear_class_voxels rejected. " << resp.message);
    return true;
  }
  if (!_voxel_grid->IsClassConfigured(*voxel_class)) {
    resp.message = "Voxel class '" + req.class_name +
                   "' is not configured under voxel_classes.";
    ROS_WARN_STREAM("clear_class_voxels rejected. " << resp.message);
    return true;
  }

  boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);
  resp.cleared_voxels =
      static_cast<uint32_t>(_voxel_grid->ClearClassVoxels(*voxel_class));
  if (resp.cleared_voxels > 0) {
    AddWholeLayerToExtraBounds();
  }
  resp.success = true;
  ROS_INFO("clear_class_voxels cleared %u %s voxels.", resp.cleared_voxels,
           req.class_name.c_str());
  return true;
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::PublishClassVoxelGrids()
/*****************************************************************************/
{
  const ros::Time stamp = ros::Time::now();
  for (const ClassVoxelPublisher& class_pub : _class_voxel_pubs) {
    sensor_msgs::PointCloud2::Ptr pc2(new sensor_msgs::PointCloud2());
    _voxel_grid->GetClassPointCloud(class_pub.voxel_class, pc2);
    pc2->header.frame_id = _global_frame;
    pc2->header.stamp = stamp;
    class_pub.publisher.publish(*pc2);
  }
}

/*****************************************************************************/
void SpatioTemporalVoxelLayer::PublishClassMap(double robot_x, double robot_y)
/*****************************************************************************/
{
  ClassMapPublisher& class_map_pub = *_class_map_publisher;
  const ros::WallTime build_start = ros::WallTime::now();
  class_map_pub.builder.Fill(class_map_pub.columns, robot_x, robot_y,
                             &class_map_pub.msg);
  const ros::Time stamp = ros::Time::now();
  class_map_pub.msg.header.frame_id = _global_frame;
  class_map_pub.msg.header.stamp = stamp;
  class_map_pub.msg.info.map_load_time = stamp;
  ROS_DEBUG_THROTTLE(
      5.0, "class_map: %u x %u cells, %zu bytes, built in %.0f us",
      class_map_pub.msg.info.width, class_map_pub.msg.info.height,
      class_map_pub.msg.mask.size() * sizeof(class_map_pub.msg.mask[0]),
      (ros::WallTime::now() - build_start).toSec() * 1e6);
  class_map_pub.publisher.publish(class_map_pub.msg);
}

void SpatioTemporalVoxelLayer::PublishBlindSpotPoint(
    const std::optional<openvdb::Vec3d>& world_coord) {
  visualization_msgs::Marker blind_spot_point;
  blind_spot_point.header.frame_id = _global_frame;
  blind_spot_point.header.stamp = ros::Time::now();
  blind_spot_point.ns = "blind_spot_point";
  blind_spot_point.id = 0;

  if (!world_coord) {
    blind_spot_point.action = visualization_msgs::Marker::DELETE;
  } else {
    blind_spot_point.type = visualization_msgs::Marker::SPHERE;
    blind_spot_point.action = visualization_msgs::Marker::ADD;
    blind_spot_point.pose.position.x = world_coord->x();
    blind_spot_point.pose.position.y = world_coord->y();
    blind_spot_point.pose.position.z = world_coord->z();
    blind_spot_point.scale.x = 0.2;
    blind_spot_point.scale.y = 0.2;
    blind_spot_point.scale.z = 0.2;
    blind_spot_point.color.a = 1.0;
    blind_spot_point.color.r = 1.0;
    blind_spot_point.color.g = 0.0;
    blind_spot_point.color.b = 1.0;
  }
  _blind_spot_pub.publish(blind_spot_point);
}

/*****************************************************************************/
bool SpatioTemporalVoxelLayer::CheckBlindSpotCallback(
    spatio_temporal_voxel_layer::CheckBlindSpot::Request& req,
    spatio_temporal_voxel_layer::CheckBlindSpot::Response& resp)
/*****************************************************************************/
{
  if (req.point.header.frame_id.empty()) {
    ROS_ERROR("CheckBlindSpot: Request point is missing a frame_id.");
    resp.success = false;
    resp.msg = "no_frame_id";
    return true;
  }
  if (req.tolerance < 0.0) {
    ROS_ERROR("CheckBlindSpot: Request tolerance is negative.");
    resp.success = false;
    resp.msg = "negative_tolerance";
    return true;
  }
  if (req.tolerance > 5.0) {
    ROS_ERROR("CheckBlindSpot: Request tolerance is unreasonably large.");
    resp.success = false;
    resp.msg = "unreasonable_tolerance";
    return true;
  }
  if (req.min_height < 0.0) {
    ROS_ERROR("CheckBlindSpot: Request min_height is negative.");
    resp.success = false;
    resp.msg = "negative_min_height";
    return true;
  }
  if (req.max_height < req.min_height) {
    ROS_ERROR("CheckBlindSpot: Request max_height is less than min_height.");
    resp.success = false;
    resp.msg = "max_height_less_than_min_height";
    return true;
  }

  geometry_msgs::PointStamped global_point;
  try {
    tf_buffer_.transform(req.point, global_point, _global_frame,
                         ros::Duration(0.5));
  } catch (tf2::TransformException& ex) {
    ROS_ERROR("CheckBlindSpot: Failed to transform pose to global frame: %s",
              ex.what());
    resp.success = false;
    resp.msg = "transform_failed";
    return true;
  }

  // Extract XY position from the query
  const double query_x = global_point.point.x;
  const double query_y = global_point.point.y;

  // 2. Define the World-Space Query Region (BBox)
  openvdb::Vec3d min_world_corner(query_x - req.tolerance,
                                  query_y - req.tolerance, req.min_height);
  openvdb::Vec3d max_world_corner(query_x + req.tolerance,
                                  query_y + req.tolerance, req.max_height);

  boost::recursive_mutex::scoped_lock lock(_voxel_grid_lock);
  std::optional<openvdb::Vec3d> blind_spot_point =
      _voxel_grid->CheckBox(min_world_corner, max_world_corner);
  PublishBlindSpotPoint(blind_spot_point);
  if (!blind_spot_point) {
    resp.success = true;
    resp.is_blind_spot = false;
    resp.msg = "no_occupied_voxel";
    return true;
  }
  resp.success = true;
  resp.closest_point.point.x = blind_spot_point->x();
  resp.closest_point.point.y = blind_spot_point->y();
  resp.closest_point.point.z = blind_spot_point->z();
  resp.closest_point.header.frame_id = _global_frame;
  resp.is_blind_spot = true;
  resp.msg = "occupied_voxel";
  return true;
}

};  // namespace spatio_temporal_voxel_layer

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(spatio_temporal_voxel_layer::SpatioTemporalVoxelLayer,
                       costmap_2d::Layer);
