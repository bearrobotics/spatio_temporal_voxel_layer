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
 * Purpose: Implement OpenVDB's voxel library with ray tracing for our
 *          internal voxel grid layer.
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

#ifndef VOLUME_GRID_H_
#define VOLUME_GRID_H_

// ROS
#include <ros/ros.h>
// STL
#include <math.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <iostream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
// msgs
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Point32.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <visualization_msgs/Marker.h>
// OpenVDB
#include <openvdb/math/Ray.h>
#include <openvdb/openvdb.h>
// measurement struct and buffer
#include <spatio_temporal_voxel_layer/class_map_columns.hpp>
#include <spatio_temporal_voxel_layer/dynamic_obstacle_tracker.hpp>
#include <spatio_temporal_voxel_layer/frustum_models/depth_camera_frustum.hpp>
#include <spatio_temporal_voxel_layer/frustum_models/footprint_clearing_prism.hpp>
#include <spatio_temporal_voxel_layer/frustum_models/footprint_frustum.hpp>
#include <spatio_temporal_voxel_layer/frustum_models/inter_sensor_decay_prism.hpp>
#include <spatio_temporal_voxel_layer/frustum_models/three_dimensional_lidar_frustum.hpp>
#include <spatio_temporal_voxel_layer/measurement_buffer.hpp>
#include <spatio_temporal_voxel_layer/robot_motion_tracker.hpp>
#include <spatio_temporal_voxel_layer/voxel_class.hpp>
// Mutex and locks
#include <boost/thread.hpp>
#include <boost/thread/recursive_mutex.hpp>

namespace volume_grid {

enum GlobalDecayModel { LINEAR = 0, EXPONENTIAL = 1, PERSISTENT = 2 };

// Structure for an occupied cell for map
struct occupany_cell {
  occupany_cell(const double& _x, const double& _y) : x(_x), y(_y) {}

  bool operator==(const occupany_cell& other) const {
    return x == other.x && y == other.y;
  }

  double x, y;
};

// Structure for wrapping frustum model and necessary metadata
struct frustum_model {
  frustum_model(std::unique_ptr<geometry::Frustum> _frustum, double _factor,
                VoxelClass _source_class)
      : frustum(std::move(_frustum)),
        accel_factor(_factor),
        source_class(_source_class) {}
  std::unique_ptr<geometry::Frustum> frustum;
  const double accel_factor;
  // A frustum only clears voxels of its own class.
  const VoxelClass source_class;
};

// Core voxel grid structure and interface
class SpatioTemporalVoxelGrid {
 public:
  // conveniences for line lengths
  typedef openvdb::math::Ray<openvdb::Real> GridRay;
  typedef openvdb::math::Ray<openvdb::Real>::Vec3T Vec3Type;

  SpatioTemporalVoxelGrid(
      const float& voxel_size, const double& background_value,
      const int& decay_model, const double& voxel_decay, const bool& pub_voxels,
      std::unique_ptr<geometry::FootprintFrustum> safety_zone_frustum,
      std::unique_ptr<geometry::InterSensorDecayPrism> inter_sensor_decay_prism,
      std::vector<std::unique_ptr<geometry::FootprintClearingPrism>>
          front_blind_spot_clearing_prisms,
      std::unique_ptr<DynamicObstacleTracker> dynamic_obstacle_tracker,
      std::unique_ptr<RobotMotionTracker> robot_motion_tracker,
      // Omitting it builds a generic-only table from voxel_decay.
      std::optional<VoxelClassTable> class_table = std::nullopt);
  ~SpatioTemporalVoxelGrid(void);

  // Core making and clearing functions
  void Mark(
      const std::vector<observation::MeasurementReading>& marking_observations);
  void operator()(const observation::MeasurementReading& obs) const;
  // extra_dynamic_clearing_frustums clear only cleared_by_dynamic_obstacles
  // classes.
  void ClearFrustums(
      const std::vector<observation::MeasurementReading>& clearing_observations,
      std::unordered_set<occupany_cell>& cleared_cells,
      std::vector<DynamicObstacleReading>& dynamic_obstacle_readings,
      std::vector<RobotMotionReading>& robot_motion_readings,
      std::vector<std::unique_ptr<geometry::IClearingFrustum>>
          extra_dynamic_clearing_frustums = {});

  /**
   * @brief Clears policy-eligible voxels within a circular area in the XY
   * plane.
   * @details Iterates through all active voxels in the grid and removes those
   * whose XY position falls within the specified circular region and whose
   * class policy has cleared_by_footprint_clear set. Voxels of other classes
   * stay; use ResetGridArea to remove every class. The Z coordinate is
   * ignored. Thread-safe operation using a mutex lock.
   * @param center_x Center X coordinate of the circular area in the global
   *                 frame (meters).
   * @param center_y Center Y coordinate of the circular area in the global
   *                 frame (meters).
   * @param radius Radius of the circular area to clear (meters).
   */
  void ClearCircularArea(double center_x, double center_y, double radius);

  /**
   * @brief Updates the robot's current pose for frustum transformations.
   * @details Stores the robot's pose which is used by safety zone frustum and
   * dynamic obstacle tracking for coordinate transformations.
   * @param x Robot's x position in the global frame (meters).
   * @param y Robot's y position in the global frame (meters).
   * @param yaw Robot's yaw orientation in the global frame (radians).
   */
  void SetRobotPose(double x, double y, double yaw);

  /**
   * @brief Adds frustum visualization markers for RViz display.
   * @details Namespaces the markers by source and gives each source a color
   * from a fixed palette, so sources sharing a camera stay distinguishable.
   * @param source_name Name of the observation source being visualized.
   * @param frustum_marker Marker array containing the frustum geometry.
   */
  void AddVisualizationMarker(
      const std::string& source_name,
      const visualization_msgs::MarkerArray& frustum_marker);

  /**
   * @brief Checks if a point is located in the sensor dead zone.
   * @details Determines whether a given 3D point falls within the robot's
   * safety zone frustum, which represents areas not visible to any sensor.
   * @param point The 3D point in world coordinates to check.
   * @return True if the point is inside the safety zone frustum (dead zone),
   *         false otherwise or if no safety zone frustum is configured.
   */
  bool IsObstacleInSensorDeadZone(const openvdb::Vec3d& point) const;

  // Get the pointcloud of the underlying occupancy grid
  void GetAllVoxelsPointCloud(sensor_msgs::PointCloud2::Ptr& pc2) const;
  void GetClassPointCloud(VoxelClass cls,
                          sensor_msgs::PointCloud2::Ptr& pc2) const;
  std::unordered_map<occupany_cell, uint>* GetFlattenedCostmap();

  void SetClassMapRecording(bool enabled);
  // Swaps with *columns; the next decay pass clears the columns swapped in.
  void TakeClassMap(ClassMapColumns* columns);

  // Clear the grid
  bool ResetGrid(void);
  void ResetGridArea(const occupany_cell& start, const occupany_cell& end,
                     bool invert_area = false);

  // Drop hit streaks, so the next hit of each affected source starts anew.
  void EraseHitStreaksOfSource(std::size_t source_index);
  void EraseAllHitStreaks(void);

  // Returns how many voxels were removed; kGeneric removes none.
  std::size_t ClearClassVoxels(VoxelClass cls);

  // Generic is always configured; any other class needs a voxel_classes entry.
  [[nodiscard]] bool IsClassConfigured(VoxelClass cls) const {
    return _class_table.IsConfigured(cls);
  }

  // Save the file to file with size information
  bool SaveGrid(const std::string& file_name, double& map_size_bytes);

  /**
   * @brief Updates the stored sensor frustum for a given sensor.
   * @details Maintains a list of the most recent sensor readings (frustums) for
   * each sensor. If the sensor already has a stored reading, it updates only if
   * the new reading is more recent. Otherwise, adds a new entry.
   * @param reading The measurement reading containing sensor name, timestamp,
   *                origin, orientation, and frustum factory.
   */
  void UpdateLastReadings(const observation::MeasurementReading& reading);

  /**
   * @brief Checks if a point is visible within any stored sensor frustum.
   * @details Iterates through all stored sensor frustums and returns true if
   * the point falls inside any of them. Used to determine if an occupied voxel
   * is currently observable or in a blind spot.
   * @param point The 3D point in world coordinates to check.
   * @return True if the point is inside at least one sensor frustum.
   */
  bool IsPointInLastSensorFrustums(const openvdb::Vec3d& point) const;

  /**
   * @brief Finds an occupied voxel in a region that is not visible to sensors.
   * @details Searches for active (occupied) voxels within the specified
   * axis-aligned bounding box in world coordinates. Returns the first voxel
   * found that is not inside any current sensor frustum (i.e., a blind spot).
   * @param min_corner Minimum corner of the search box in world coordinates.
   * @param max_corner Maximum corner of the search box in world coordinates.
   * @return World coordinates of an occupied blind spot voxel, or nullopt if
   *         no blind spot exists in the region.
   */
  std::optional<openvdb::Vec3d> CheckBox(
      const openvdb::Vec3d& min_corner, const openvdb::Vec3d& max_corner) const;

  /**
   * @brief Finds all active voxels at a given XY location within a tolerance.
   * @param x The x coordinate to search at.
   * @param y The y coordinate to search at.
   * @param tolerance The radial distance tolerance for matching voxels.
   * @return A vector of world coordinates of all matching voxels.
   */
  std::vector<openvdb::Vec3d> GetVoxelsAtXY(double x, double y,
                                            double tolerance) const;

 protected:
  // Initialize grid metadata and library
  void InitializeGrid(void);

  // grid accessor methods
  bool MarkGridPoint(const openvdb::Coord& pt, double value,
                     openvdb::DoubleGrid::Accessor& value_accessor) const;
  bool MarkClassifiedPoint(const openvdb::Coord& pt, double mark_time,
                           VoxelClass cls,
                           openvdb::DoubleGrid::Accessor& value_accessor,
                           openvdb::Int32Grid::Accessor& class_accessor) const;
  bool ClearGridPoint(const openvdb::Coord& pt,
                      openvdb::DoubleGrid::Accessor& value_accessor,
                      openvdb::Int32Grid::Accessor& class_accessor) const;

  // Observations of one source that hit one voxel.
  // A hit is a numbered observation with a point in the voxel.
  // A miss is a numbered observation with no point in the voxel.
  // An observation read again is neither a hit nor a miss.
  struct VoxelHitStreak {
    VoxelClass source_class = VoxelClass::kGeneric;
    int32_t hits = 0;
    uint64_t last_hit_observation_sequence_number = 0;
    ros::Time last_hit_stamp;
    // Counts the observation once and returns the hits so far.
    int32_t RecordHit(uint64_t observation_sequence_number,
                      const ros::Time& observation_stamp,
                      const observation::HitStreakPolicy& hit_streak_policy);
    // A hit at this observation would start a new streak.
    bool IsBrokenBefore(
        uint64_t observation_sequence_number,
        const ros::Time& observation_stamp,
        const observation::HitStreakPolicy& hit_streak_policy) const;
  };
  // One voxel as seen by one source.
  struct VoxelSourceKey {
    openvdb::Coord coord;
    std::size_t source_index = 0;
    bool operator==(const VoxelSourceKey& other) const {
      return coord == other.coord && source_index == other.source_index;
    }
  };
  struct VoxelSourceKeyHash {
    // Spreads the small source index over the hash bits.
    static constexpr std::size_t kSourceIndexSpread = 0x9e3779b97f4a7c15ULL;
    std::size_t operator()(const VoxelSourceKey& key) const {
      return std::hash<openvdb::Coord>()(key.coord) ^
             (key.source_index * kSourceIndexSpread);
    }
  };
  // Counts the observation in the source's streak on pt and returns the hits.
  int32_t RecordVoxelHit(const openvdb::Coord& pt,
                         const observation::MeasurementReading& obs) const;
  void EraseHitStreak(const openvdb::Coord& pt, std::size_t source_index) const;
  void EraseBrokenHitStreaks(
      const std::unordered_map<std::size_t,
                               const observation::MeasurementReading*>&
          newest_reading_by_source);

  // Check occupancy status of the grid
  bool IsGridEmpty(void) const;

  // Get time information for clearing
  double GetTemporalClearingDuration(double time_delta, double decay_seconds);
  double GetFrustumAcceleration(const double& time_delta,
                                const double& acceleration_factor);
  void TemporalClearAndGenerateCostmap(
      std::vector<frustum_model>& frustums,
      std::unordered_set<occupany_cell>& cleared_cells,
      std::vector<std::unique_ptr<geometry::IClearingFrustum>>&
          dynamic_obstacle_frustums);

  // Populate the costmap ROS api and pointcloud with a marked point
  void PopulateCostmapAndPointcloud(const openvdb::Coord& pt_index,
                                    const openvdb::Vec3d& pose_world,
                                    VoxelClass cls);
  void FillPointCloud(const std::vector<geometry_msgs::Point32>& points,
                      sensor_msgs::PointCloud2::Ptr& pc2) const;

  // Utilities for tranformation
  openvdb::Vec3d WorldToIndex(const openvdb::Vec3d& coord) const;
  openvdb::Vec3d IndexToWorld(const openvdb::Coord& coord) const;

  [[nodiscard]] bool IsInsideFrontBlindSpot(const openvdb::Vec3d& point) const;

  struct LastReading {
    ros::Time time;
    std::string source_name;
    std::unique_ptr<geometry::Frustum> frustum;
  };
  std::vector<LastReading> last_readings_;

  mutable openvdb::DoubleGrid::Ptr _grid;
  // Holds only non-generic voxels, so it is a subset of _grid.
  mutable openvdb::Int32Grid::Ptr _class_grid;

  // Streaks that have not passed every gate yet.
  mutable std::unordered_map<VoxelSourceKey, VoxelHitStreak, VoxelSourceKeyHash>
      _hit_streaks;

  const VoxelClassTable _class_table;
  int _decay_model;
  double _background_value, _voxel_size;
  bool _pub_voxels;
  std::vector<geometry_msgs::Point32>* _grid_points;
  // The points each class publishes, refilled by every decay pass.
  std::array<std::vector<geometry_msgs::Point32>, kVoxelClassCount>
      _class_points;
  std::unordered_map<occupany_cell, uint>* _cost_map;
  bool _class_map_recording = false;
  ClassMapColumns _class_map;
  boost::mutex _grid_lock;
  std::unique_ptr<geometry::FootprintFrustum> _safety_zone_frustum;
  std::unique_ptr<geometry::InterSensorDecayPrism> _inter_sensor_decay_prism;
  std::vector<std::unique_ptr<geometry::FootprintClearingPrism>>
      _front_blind_spot_clearing_prisms;
  std::unique_ptr<DynamicObstacleTracker> _dynamic_obstacle_tracker;
  std::unique_ptr<RobotMotionTracker> _robot_motion_tracker;
  ros::NodeHandle _nh;
  ros::Publisher _frustum_viz_pub;
  double _robot_x;
  double _robot_y;
  double _robot_yaw;
  visualization_msgs::MarkerArray _frustum_markers;
  std::unordered_map<std::string, std_msgs::ColorRGBA> _source_colors;
};

}  // namespace volume_grid

// hash function for unordered_map of occupancy_cells
namespace std {
template <>
struct hash<volume_grid::occupany_cell> {
  std::size_t operator()(const volume_grid::occupany_cell& k) const {
    return ((std::hash<double>()(k.x) ^ (std::hash<double>()(k.y) << 1)) >> 1);
  }
};

}  // namespace std

#endif
