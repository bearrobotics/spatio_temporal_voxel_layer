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

#include "spatio_temporal_voxel_layer/dynamic_object_boxes.hpp"

#include <algorithm>
#include <optional>
#include <utility>

namespace spatio_temporal_voxel_layer {

std::unique_ptr<DynamicObjectBoxes> DynamicObjectBoxes::Create(
    const DynamicObjectTracker::Config& config, Clock clock) {
  std::unique_ptr<DynamicObjectTracker> tracker =
      DynamicObjectTracker::Create(config);
  if (!tracker || !clock) {
    return nullptr;
  }
  return std::unique_ptr<DynamicObjectBoxes>(new DynamicObjectBoxes(
      std::move(tracker), config.past_time_window_s, std::move(clock)));
}

DynamicObjectBoxes::DynamicObjectBoxes(
    std::unique_ptr<DynamicObjectTracker> tracker, double past_time_window_s,
    Clock clock)
    : past_time_window_s_(past_time_window_s),
      clock_(std::move(clock)),
      tracker_(std::move(tracker)) {}

DynamicObjectBoxes::AddObjectListResult DynamicObjectBoxes::AddObjectList(
    const bear_msgs::ObjectList& list) {
  AddObjectListResult result;
  std::scoped_lock lock(mutex_);
  const ros::Time now = clock_();
  if (list.header.stamp > now + ros::Duration(kMaxStampAheadOfClockS)) {
    result.outcome = ListOutcome::kStampedAheadOfClock;
    return result;
  }
  // Readings age from arrival, so a late list would clear its stale boxes
  // for a full window.
  if ((now - list.header.stamp).toSec() > past_time_window_s_) {
    result.outcome = ListOutcome::kStampedBeforeTimeWindow;
    return result;
  }
  // A Reset later than now means the clock jumped back.
  if (reset_time_ > now) {
    reset_time_ = now;
  }
  if (list.header.stamp < reset_time_) {
    result.outcome = ListOutcome::kDetectedBeforeReset;
    return result;
  }
  buffered_readings_.erase(
      std::remove_if(buffered_readings_.begin(), buffered_readings_.end(),
                     [&](const DynamicObjectReading& reading) {
                       return !IsInTimeWindow(reading, now,
                                              past_time_window_s_);
                     }),
      buffered_readings_.end());
  for (const bear_msgs::Object& object : list.object_list) {
    if (std::optional<DynamicObjectReading> reading =
            ToDynamicObjectReading(object, now)) {
      buffered_readings_.push_back(std::move(*reading));
    } else {
      ++result.skipped_object_count;
    }
  }
  return result;
}

FootprintsByObjectId DynamicObjectBoxes::UpdateAndGetFootprints() {
  std::scoped_lock lock(mutex_);
  const ros::Time now = clock_();
  FootprintsByObjectId footprints_by_object_id =
      tracker_->AddReadingsAndGetFootprints(buffered_readings_, now);
  buffered_readings_.clear();
  return footprints_by_object_id;
}

void DynamicObjectBoxes::Reset() {
  std::scoped_lock lock(mutex_);
  buffered_readings_.clear();
  tracker_->ForgetAllReadings();
  reset_time_ = clock_();
}

}  // namespace spatio_temporal_voxel_layer
