/********************************************************************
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
 * Purpose: buffer incoming measurements for grid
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
 *  - CheckBlindSpot and ClearRobotFootprint services
 *  - Sensor data filtering (noise filter, frustum-based filtering)
 *  - Safety zone frustum support
 *  - Per-voxel-class obstacle policies (per-class decay and clearing)
 *  - Frustums identified per observation source instead of sensor frame
 *  - Various bug fixes and performance improvements
 *    (see git history for detailed per-commit changes)
 * Contributors:
 *  - Vincent Benenati (vincent.benenati@bearrobotics.ai)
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

#ifndef MEASUREMENT_BUFFER_H_
#define MEASUREMENT_BUFFER_H_

// measurement structs
#include <spatio_temporal_voxel_layer/measurement_reading.h>

#include <spatio_temporal_voxel_layer/voxel_class.hpp>
// PCL
#include <pcl_conversions/pcl_conversions.h>
// STL
#include <cstddef>
#include <cstdint>
#include <list>
#include <memory>
#include <string>
#include <vector>
// ROS
#include <ros/ros.h>
#include <ros/time.h>
// TF
#include <tf2_ros/buffer.h>

#include "message_filters/subscriber.h"
#include "spatio_temporal_voxel_layer/filter_interface.h"
// msgs
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/PointCloud2.h>
// Mutex
#include <boost/thread.hpp>
#include <string>
namespace buffer {

// conveniences for line lengths
typedef std::list<observation::MeasurementReading>::iterator readings_iter;
typedef sensor_msgs::PointCloud2::Ptr point_cloud_ptr;

// Measurement buffer
class MeasurementBuffer {
 public:
  MeasurementBuffer(
      const std::string& topic_name, const std::string& source_name,
      const double& observation_keep_time, const double& expected_update_rate,
      const double& obstacle_range, const double& min_obstacle_range,
      tf2_ros::Buffer& tf, const std::string& global_frame,
      const std::string& sensor_frame, const double& tf_tolerance,
      const double& decay_acceleration, const bool& marking,
      const bool& clearing, volume_grid::VoxelClass voxel_class,
      std::size_t source_index, observation::HitStreakPolicy hit_streak_policy,
      double voxel_size,
      std::unique_ptr<spatio_temporal_voxel_layer::Filter> filter,
      const bool& enabled, const bool& clear_buffer_after_reading,
      FrustumFactoryFactory::FrustumFactory frustrum_factory);
  std::string GetTopic() const;
  ~MeasurementBuffer(void);

  // Buffers for different types of pointclouds
  void BufferROSCloud(const sensor_msgs::PointCloud2& cloud);

  // Get measurements from the buffer
  void GetReadings(std::vector<observation::MeasurementReading>& observations);
  // Numbers the unread observations before handing the readings over.
  void GetMarkingReadings(
      std::vector<observation::MeasurementReading>& observations);

  // enabler setter getter
  bool IsEnabled(void) const;
  void SetEnabled(const bool& enabled);

  // State knoweldge if sensors are operating as expected
  bool UpdatedAtExpectedRate(void) const;
  void ResetLastUpdatedTime(void);
  void ResetAllMeasurements(void);
  bool ClearAfterReading(void);

  // Public mutex locks
  void Lock(void);
  void Unlock(void);

 private:
  // Removing old observations from buffer
  void RemoveStaleObservations(void);

  tf2_ros::Buffer& _buffer;
  const ros::Duration _observation_keep_time, _expected_update_rate;
  boost::recursive_mutex _lock;
  ros::Time _last_updated;
  std::string _global_frame, _topic_name, _source_name, _sensor_frame;
  std::list<observation::MeasurementReading> _observation_list;
  double _obstacle_range, _min_obstacle_range, _tf_tolerance;
  double _decay_acceleration, _voxel_size;
  volume_grid::VoxelClass _voxel_class;
  std::size_t _source_index;
  observation::HitStreakPolicy _hit_streak_policy;
  // Sequence number of the last observation the grid read for marking.
  uint64_t _last_assigned_observation_sequence_number = 0;
  bool _marking, _clearing, _clear_buffer_after_reading, _enabled;
  std::unique_ptr<spatio_temporal_voxel_layer::Filter> _filter;
  FrustumFactoryFactory::FrustumFactory _frustrum_factory;
};

}  // namespace buffer

#endif  // MEASUREMENT_BUFFER_H_
