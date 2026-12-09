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

#ifndef SPATIO_TEMPORAL_VOXEL_LAYER_DYNAMIC_OBJECT_BOXES_HPP_
#define SPATIO_TEMPORAL_VOXEL_LAYER_DYNAMIC_OBJECT_BOXES_HPP_

#include <functional>
#include <memory>
#include <mutex>
#include <vector>

#include "bear_msgs/ObjectList.h"
#include "ros/ros.h"
#include "spatio_temporal_voxel_layer/dynamic_object_tracker.hpp"

namespace spatio_temporal_voxel_layer {

// The moving object boxes that clear the voxel grid. Thread-safe: AddObjectList
// runs on the global callback queue, UpdateAndGetFootprints in updateBounds,
// and Reset in ResetGrid.
class DynamicObjectBoxes {
 public:
  using Clock = std::function<ros::Time()>;

  enum class ListOutcome {
    kAdded,
    kDetectedBeforeReset,
    kStampedAheadOfClock,
    kStampedBeforeTimeWindow,
  };

  struct AddObjectListResult {
    ListOutcome outcome = ListOutcome::kAdded;
    int skipped_object_count = 0;
  };

  // Must exceed kMaxLag of time_offset_correlator.h (0.2 s) plus one /clock
  // tick.
  // Must stay below the clock jump back of a simulation or bag restart.
  static constexpr double kMaxStampAheadOfClockS = 1.0;

  // nullptr when config is invalid or clock is empty.
  [[nodiscard]] static std::unique_ptr<DynamicObjectBoxes> Create(
      const DynamicObjectTracker::Config& config, Clock clock);

  // A clock earlier than the last Reset moves the Reset time to the clock.
  // A list stamped more than kMaxStampAheadOfClockS after now, more than
  // past_time_window_s before now, or before the Reset time adds no box.
  // Also forgets buffered readings that left the time window, so the buffer
  // stays bounded while UpdateAndGetFootprints is not called.
  [[nodiscard]] AddObjectListResult AddObjectList(
      const bear_msgs::ObjectList& list);

  // Moves the lists added since the last call into the time window and
  // returns every footprint in the window.
  [[nodiscard]] FootprintsByObjectId UpdateAndGetFootprints();

  // Drops every box; AddObjectList then drops lists detected before this call.
  void Reset();

  [[nodiscard]] double past_time_window_s() const {
    return past_time_window_s_;
  }

 private:
  DynamicObjectBoxes(std::unique_ptr<DynamicObjectTracker> tracker,
                     double past_time_window_s, Clock clock);

  const double past_time_window_s_;
  // Called only while holding mutex_.
  const Clock clock_;
  std::mutex mutex_;
  // Guarded by mutex_.
  std::unique_ptr<DynamicObjectTracker> tracker_;
  std::vector<DynamicObjectReading> buffered_readings_;
  ros::Time reset_time_;
};

}  // namespace spatio_temporal_voxel_layer

#endif  // SPATIO_TEMPORAL_VOXEL_LAYER_DYNAMIC_OBJECT_BOXES_HPP_
