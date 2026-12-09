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

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "bear_msgs/Object.h"
#include "bear_msgs/ObjectList.h"
#include "gtest/gtest.h"
#include "ros/ros.h"
#include "spatio_temporal_voxel_layer/dynamic_object_boxes.hpp"
#include "spatio_temporal_voxel_layer/dynamic_object_tracker.hpp"
#include "spatio_temporal_voxel_layer/frustum_models/bounded_polygons_frustum.h"
#include "spatio_temporal_voxel_layer/frustum_models/clearing_frustum.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "visualization_msgs/Marker.h"
#include "visualization_msgs/MarkerArray.h"

namespace {

using geometry::BoundedPolygons;
using geometry::IClearingFrustum;
using spatio_temporal_voxel_layer::DynamicObjectBoxes;
using spatio_temporal_voxel_layer::DynamicObjectClearingParams;
using spatio_temporal_voxel_layer::DynamicObjectReading;
using spatio_temporal_voxel_layer::DynamicObjectTracker;
using spatio_temporal_voxel_layer::ToClearingFrustums;
using spatio_temporal_voxel_layer::ToDynamicObjectReading;
using spatio_temporal_voxel_layer::ToFootprintMarkers;
using ListOutcome = DynamicObjectBoxes::ListOutcome;

constexpr double kTimeWindowS = 1.0;
constexpr double kTolerance = 1e-9;
const ros::Time kNow(1000.0);
constexpr uint32_t kObjectId = 7;

DynamicObjectTracker::Config MakeValidConfig() {
  DynamicObjectTracker::Config config;
  config.past_time_window_s = kTimeWindowS;
  config.footprint_margin_m = 0.0;
  return config;
}

std::unique_ptr<DynamicObjectTracker> MakeTracker(
    double footprint_margin_m = 0.0) {
  DynamicObjectTracker::Config config = MakeValidConfig();
  config.footprint_margin_m = footprint_margin_m;
  std::unique_ptr<DynamicObjectTracker> tracker =
      DynamicObjectTracker::Create(config);
  if (tracker == nullptr) {
    throw std::logic_error("MakeValidConfig() no longer passes IsValid()");
  }
  return tracker;
}

std::vector<std::unique_ptr<IClearingFrustum>> UpdateAndGetFrustums(
    DynamicObjectTracker& tracker,
    const std::vector<DynamicObjectReading>& readings, const ros::Time& now) {
  return ToClearingFrustums(tracker.AddReadingsAndGetFootprints(readings, now));
}

// A box 2 m long and 1 m wide, heading +x unless yaw says otherwise.
DynamicObjectReading MakeReading(uint32_t object_id, double x, double y,
                                 const ros::Time& received_time = kNow,
                                 double yaw = 0.0) {
  DynamicObjectReading reading;
  reading.object_id = object_id;
  reading.received_time = received_time;
  reading.center = Eigen::Vector2d(x, y);
  reading.yaw = yaw;
  reading.length_m = 2.0;
  reading.width_m = 1.0;
  return reading;
}

bear_msgs::Object MakeObject() {
  bear_msgs::Object object;
  object.object_id = kObjectId;
  object.center_pose.position.x = 3.0;
  object.center_pose.position.y = -2.0;
  tf2::Quaternion heading;
  heading.setRPY(0.0, 0.0, 0.4);
  object.center_pose.orientation = tf2::toMsg(heading);
  object.object_length = 4.0F;
  object.object_width = 2.0F;
  object.object_height = 1.5F;
  object.is_dynamic = true;
  object.is_valid_pose = true;
  return object;
}

bool IsInsideAny(const std::vector<std::unique_ptr<IClearingFrustum>>& frustums,
                 double x, double y) {
  for (const std::unique_ptr<IClearingFrustum>& frustum : frustums) {
    if (frustum->IsInside(openvdb::Vec3d(x, y, 0.5))) {
      return true;
    }
  }
  return false;
}

bear_msgs::ObjectList MakeObjectList(const ros::Time& detection_stamp) {
  bear_msgs::ObjectList list;
  list.header.frame_id = "map";
  list.header.stamp = detection_stamp;
  list.object_list.push_back(MakeObject());
  return list;
}

// clock_time must outlive the returned boxes.
std::unique_ptr<DynamicObjectBoxes> MakeBoxes(const ros::Time& clock_time) {
  std::unique_ptr<DynamicObjectBoxes> boxes = DynamicObjectBoxes::Create(
      MakeValidConfig(), [&clock_time] { return clock_time; });
  if (boxes == nullptr) {
    throw std::logic_error("MakeValidConfig() no longer passes IsValid()");
  }
  return boxes;
}
std::unique_ptr<DynamicObjectBoxes> MakeBoxes(const ros::Time&&) = delete;

TEST(ToDynamicObjectReadingTest, TakesTheFootprintOfTheObject) {
  const std::optional<DynamicObjectReading> reading =
      ToDynamicObjectReading(MakeObject(), kNow);

  ASSERT_TRUE(reading.has_value());
  EXPECT_EQ(reading->object_id, kObjectId);
  EXPECT_EQ(reading->received_time, kNow);
  EXPECT_DOUBLE_EQ(reading->center.x(), 3.0);
  EXPECT_DOUBLE_EQ(reading->center.y(), -2.0);
  EXPECT_NEAR(reading->yaw, 0.4, kTolerance);
  EXPECT_DOUBLE_EQ(reading->length_m, 4.0);
  EXPECT_DOUBLE_EQ(reading->width_m, 2.0);
}

TEST(ToDynamicObjectReadingTest, RejectsAnObjectThatIsNotDynamic) {
  bear_msgs::Object object = MakeObject();
  object.is_dynamic = false;

  EXPECT_FALSE(ToDynamicObjectReading(object, kNow).has_value());
}

TEST(ToDynamicObjectReadingTest, RejectsAPoseFlaggedInvalid) {
  bear_msgs::Object object = MakeObject();
  object.is_valid_pose = false;

  EXPECT_FALSE(ToDynamicObjectReading(object, kNow).has_value());
}

// position.z is not read: the footprint is two dimensional.
TEST(ToDynamicObjectReadingTest, RejectsEveryNonFinitePoseValueItReads) {
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
    for (std::size_t field = 0; field < 6; ++field) {
      bear_msgs::Object object = MakeObject();
      geometry_msgs::Pose& pose = object.center_pose;
      const std::array<std::pair<const char*, double*>, 6> fields = {{
          {"position.x", &pose.position.x},
          {"position.y", &pose.position.y},
          {"orientation.x", &pose.orientation.x},
          {"orientation.y", &pose.orientation.y},
          {"orientation.z", &pose.orientation.z},
          {"orientation.w", &pose.orientation.w},
      }};
      *fields[field].second = bad;

      EXPECT_FALSE(ToDynamicObjectReading(object, kNow).has_value())
          << fields[field].first << " = " << bad;
    }
  }
}

TEST(ToDynamicObjectReadingTest, RejectsAZeroQuaternion) {
  bear_msgs::Object object = MakeObject();
  object.center_pose.orientation = geometry_msgs::Quaternion();

  EXPECT_FALSE(ToDynamicObjectReading(object, kNow).has_value());
}

TEST(ToDynamicObjectReadingTest, RejectsASideThatIsNotFiniteAndPositive) {
  for (const float bad : {0.0F, -1.0F, std::numeric_limits<float>::quiet_NaN(),
                          std::numeric_limits<float>::infinity()}) {
    bear_msgs::Object without_length = MakeObject();
    without_length.object_length = bad;
    bear_msgs::Object without_width = MakeObject();
    without_width.object_width = bad;

    EXPECT_FALSE(ToDynamicObjectReading(without_length, kNow).has_value())
        << "object_length = " << bad;
    EXPECT_FALSE(ToDynamicObjectReading(without_width, kNow).has_value())
        << "object_width = " << bad;
  }
}

TEST(DynamicObjectClearingParamsTest, LoadsEveryKey) {
  ros::NodeHandle nh("/dynamic_object_tracker/valid");

  const std::optional<DynamicObjectClearingParams> params =
      DynamicObjectClearingParams::Load(nh);

  ASSERT_TRUE(params.has_value());
  EXPECT_TRUE(params->enable);
  EXPECT_EQ(params->topic, "/object_points/dynamic_objects");
  EXPECT_TRUE(params->publish_visualization);
  EXPECT_DOUBLE_EQ(params->tracker.past_time_window_s, 1.5);
  EXPECT_DOUBLE_EQ(params->tracker.footprint_margin_m, 0.1);
}

TEST(DynamicObjectClearingParamsTest, NeedsEveryKey) {
  for (const char* block :
       {"without_enable", "without_topic", "without_past_time_window_s",
        "without_footprint_margin_m", "without_publish_visualization"}) {
    ros::NodeHandle nh(std::string("/dynamic_object_tracker/") + block);
    EXPECT_FALSE(DynamicObjectClearingParams::Load(nh).has_value()) << block;
  }
}

TEST(DynamicObjectTrackerConfigTest, AcceptsTheValidConfig) {
  EXPECT_TRUE(MakeValidConfig().IsValid());
}

TEST(DynamicObjectTrackerConfigTest, RejectsATimeWindowThatIsNotPositive) {
  for (const double past_time_window_s :
       {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    DynamicObjectTracker::Config config = MakeValidConfig();
    config.past_time_window_s = past_time_window_s;
    EXPECT_FALSE(config.IsValid()) << past_time_window_s;
  }
}

TEST(DynamicObjectTrackerConfigTest, RejectsANegativeOrNonFiniteMargin) {
  for (const double footprint_margin_m :
       {-0.1, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    DynamicObjectTracker::Config config = MakeValidConfig();
    config.footprint_margin_m = footprint_margin_m;
    EXPECT_FALSE(config.IsValid()) << footprint_margin_m;
  }
}

TEST(DynamicObjectTrackerTest, CreateReturnsNullForAnInvalidConfig) {
  DynamicObjectTracker::Config config = MakeValidConfig();
  config.past_time_window_s = 0.0;

  EXPECT_EQ(DynamicObjectTracker::Create(config), nullptr);
}

TEST(DynamicObjectTrackerTest, OneReadingClearsTheFootprintOfTheBox) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(*tracker, {MakeReading(1, 5.0, 5.0)}, kNow);

  ASSERT_EQ(frustums.size(), 1U);
  EXPECT_TRUE(IsInsideAny(frustums, 5.0, 5.0));
  EXPECT_TRUE(IsInsideAny(frustums, 5.9, 5.4));
  EXPECT_FALSE(IsInsideAny(frustums, 6.1, 5.0)) << "past the box front";
  EXPECT_FALSE(IsInsideAny(frustums, 5.0, 5.6)) << "past the box side";
}

// At +45 degrees the 2 m length runs toward +x +y, not +x -y.
TEST(DynamicObjectTrackerTest, TurnsTheFootprintByTheYaw) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(*tracker,
                           {MakeReading(1, 5.0, 5.0, kNow, M_PI / 4.0)}, kNow);

  EXPECT_TRUE(IsInsideAny(frustums, 5.6, 5.6));
  EXPECT_FALSE(IsInsideAny(frustums, 5.6, 4.4));
}

TEST(DynamicObjectTrackerTest, GrowsTheFootprintByTheMargin) {
  const std::unique_ptr<DynamicObjectTracker> tracker =
      MakeTracker(/*footprint_margin_m=*/0.3);

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(*tracker, {MakeReading(1, 5.0, 5.0)}, kNow);

  EXPECT_TRUE(IsInsideAny(frustums, 6.2, 5.0));
  EXPECT_TRUE(IsInsideAny(frustums, 5.0, 5.7));
  EXPECT_FALSE(IsInsideAny(frustums, 6.4, 5.0));
}

TEST(DynamicObjectTrackerTest, ClearsEveryBoxOfOneObjectInTheWindow) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();
  UpdateAndGetFrustums(
      *tracker, {MakeReading(1, 0.0, 0.0, kNow - ros::Duration(0.5))}, kNow);

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(*tracker, {MakeReading(1, 1.5, 0.0)}, kNow);

  ASSERT_EQ(frustums.size(), 1U);
  EXPECT_TRUE(IsInsideAny(frustums, -0.9, 0.0)) << "inside the older box";
  EXPECT_TRUE(IsInsideAny(frustums, 2.4, 0.0)) << "inside the newer box";
  EXPECT_FALSE(IsInsideAny(frustums, 0.75, 0.6)) << "beside both boxes";
}

// A jumping or shared tracking id must not clear the gap between two boxes.
TEST(DynamicObjectTrackerTest, LeavesTheGapBetweenTwoBoxesOfOneObject) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();
  UpdateAndGetFrustums(
      *tracker, {MakeReading(1, 0.0, 0.0, kNow - ros::Duration(0.5))}, kNow);

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(*tracker, {MakeReading(1, 6.0, 0.0)}, kNow);

  ASSERT_EQ(frustums.size(), 1U);
  EXPECT_TRUE(IsInsideAny(frustums, 0.0, 0.0));
  EXPECT_TRUE(IsInsideAny(frustums, 6.0, 0.0));
  EXPECT_FALSE(IsInsideAny(frustums, 3.0, 0.0));
}

TEST(DynamicObjectTrackerTest, KeepsTheAreasOfTwoObjectsApart) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(
          *tracker, {MakeReading(1, 0.0, 0.0), MakeReading(2, 6.0, 0.0)}, kNow);

  ASSERT_EQ(frustums.size(), 2U);
  EXPECT_TRUE(IsInsideAny(frustums, 0.0, 0.0));
  EXPECT_TRUE(IsInsideAny(frustums, 6.0, 0.0));
  EXPECT_FALSE(IsInsideAny(frustums, 3.0, 0.0))
      << "two objects must not join into one clearing area";
}

TEST(DynamicObjectTrackerTest, ForgetsAReadingOlderThanTheTimeWindow) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();
  const ros::Time before_the_window = kNow - ros::Duration(kTimeWindowS + 0.1);
  UpdateAndGetFrustums(*tracker, {MakeReading(1, 0.0, 0.0, before_the_window)},
                       before_the_window);

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(*tracker, {MakeReading(1, 6.0, 0.0)}, kNow);

  ASSERT_EQ(frustums.size(), 1U);
  EXPECT_TRUE(IsInsideAny(frustums, 6.0, 0.0));
  EXPECT_FALSE(IsInsideAny(frustums, 0.0, 0.0));
  EXPECT_FALSE(IsInsideAny(frustums, 3.0, 0.0));
}

TEST(DynamicObjectTrackerTest, KeepsClearingInsideTheWindowWithoutANewReading) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();
  UpdateAndGetFrustums(*tracker, {MakeReading(1, 0.0, 0.0)}, kNow);

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(*tracker, {},
                           kNow + ros::Duration(kTimeWindowS - 0.1));

  EXPECT_TRUE(IsInsideAny(frustums, 0.0, 0.0));
}

TEST(DynamicObjectTrackerTest, StopsClearingOnceEveryReadingLeftTheWindow) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();
  UpdateAndGetFrustums(*tracker, {MakeReading(1, 0.0, 0.0)}, kNow);

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(*tracker, {},
                           kNow + ros::Duration(kTimeWindowS + 0.1));

  EXPECT_TRUE(frustums.empty());
}

TEST(DynamicObjectTrackerTest, ForgetAllReadingsStopsClearingAtOnce) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();
  UpdateAndGetFrustums(*tracker, {MakeReading(1, 0.0, 0.0)}, kNow);

  tracker->ForgetAllReadings();

  EXPECT_TRUE(UpdateAndGetFrustums(*tracker, {}, kNow).empty())
      << "a pose reset must drop the boxes placed with the old pose";
}

TEST(DynamicObjectTrackerTest, ForgetsAReadingFromAfterNow) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();

  const std::vector<std::unique_ptr<IClearingFrustum>> frustums =
      UpdateAndGetFrustums(
          *tracker, {MakeReading(1, 0.0, 0.0, kNow + ros::Duration(5.0))},
          kNow);

  EXPECT_TRUE(frustums.empty())
      << "a reading from before a clock jump back must be forgotten";
}

TEST(DynamicObjectBoxesTest, CreateReturnsNullForAnInvalidConfig) {
  DynamicObjectTracker::Config config = MakeValidConfig();
  config.past_time_window_s = 0.0;

  EXPECT_EQ(DynamicObjectBoxes::Create(config, [] { return kNow; }), nullptr);
}

TEST(DynamicObjectBoxesTest, CreateReturnsNullForAnEmptyClock) {
  EXPECT_EQ(DynamicObjectBoxes::Create(MakeValidConfig(),
                                       DynamicObjectBoxes::Clock()),
            nullptr);
}

TEST(DynamicObjectBoxesTest, AddedListGivesAFootprintOnTheNextUpdate) {
  const ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);

  const DynamicObjectBoxes::AddObjectListResult result =
      boxes->AddObjectList(MakeObjectList(kNow));

  EXPECT_EQ(result.outcome, ListOutcome::kAdded);
  EXPECT_EQ(result.skipped_object_count, 0);
  EXPECT_EQ(boxes->UpdateAndGetFootprints().count(kObjectId), 1u);
}

TEST(DynamicObjectBoxesTest, CountsTheObjectsAListSkips) {
  const ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  bear_msgs::ObjectList list = MakeObjectList(kNow);
  list.object_list.push_back(MakeObject());
  list.object_list.back().is_dynamic = false;

  EXPECT_EQ(boxes->AddObjectList(list).skipped_object_count, 1);
}

TEST(DynamicObjectBoxesTest, DropsAListDetectedBeforeTheReset) {
  ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  boxes->Reset();
  clock_time = kNow + ros::Duration(0.1);

  const DynamicObjectBoxes::AddObjectListResult result =
      boxes->AddObjectList(MakeObjectList(kNow - ros::Duration(0.1)));

  EXPECT_EQ(result.outcome, ListOutcome::kDetectedBeforeReset);
  EXPECT_TRUE(boxes->UpdateAndGetFootprints().empty());
}

TEST(DynamicObjectBoxesTest, KeepsAListDetectedAtTheReset) {
  ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  boxes->Reset();
  clock_time = kNow + ros::Duration(0.1);

  EXPECT_EQ(boxes->AddObjectList(MakeObjectList(kNow)).outcome,
            ListOutcome::kAdded);
  EXPECT_FALSE(boxes->UpdateAndGetFootprints().empty());
}

TEST(DynamicObjectBoxesTest, ResetDropsTheKeptAndTheBufferedBoxes) {
  const ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  (void)boxes->AddObjectList(MakeObjectList(kNow));
  ASSERT_FALSE(boxes->UpdateAndGetFootprints().empty());
  (void)boxes->AddObjectList(MakeObjectList(kNow));

  boxes->Reset();

  EXPECT_TRUE(boxes->UpdateAndGetFootprints().empty());
}

TEST(DynamicObjectBoxesTest, KeepsListsDetectedAfterAClockJumpBack) {
  ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  boxes->Reset();
  const ros::Time after_jump_back = kNow - ros::Duration(60.0);
  clock_time = after_jump_back;

  EXPECT_EQ(boxes->AddObjectList(MakeObjectList(after_jump_back)).outcome,
            ListOutcome::kAdded)
      << "a reset from before the jump must not drop every later list";
  EXPECT_FALSE(boxes->UpdateAndGetFootprints().empty());

  clock_time = kNow + ros::Duration(0.5);
  EXPECT_EQ(
      boxes->AddObjectList(MakeObjectList(kNow - ros::Duration(0.1))).outcome,
      ListOutcome::kAdded)
      << "a list detected after the jump back must still pass once the clock "
         "passes the old reset time";
}

TEST(DynamicObjectBoxesTest, DropsAPreResetListAfterASmallClockJumpBack) {
  ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  boxes->Reset();
  clock_time = kNow - ros::Duration(0.05);

  EXPECT_EQ(
      boxes->AddObjectList(MakeObjectList(kNow - ros::Duration(0.1))).outcome,
      ListOutcome::kDetectedBeforeReset);
  EXPECT_TRUE(boxes->UpdateAndGetFootprints().empty());
}

TEST(DynamicObjectBoxesTest, DropsAPreResetListAfterALargeClockJumpBack) {
  ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  boxes->Reset();
  clock_time = kNow - ros::Duration(60.0);

  EXPECT_EQ(
      boxes->AddObjectList(MakeObjectList(kNow - ros::Duration(0.1))).outcome,
      ListOutcome::kStampedAheadOfClock);
  EXPECT_TRUE(boxes->UpdateAndGetFootprints().empty());
}

// kMaxLag of time_offset_correlator.h allows a 0.2 s image_time_offset.
TEST(DynamicObjectBoxesTest, KeepsAListStampedSlightlyAheadOfTheClock) {
  const ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);

  EXPECT_EQ(
      boxes->AddObjectList(MakeObjectList(kNow + ros::Duration(0.2))).outcome,
      ListOutcome::kAdded);
  EXPECT_FALSE(boxes->UpdateAndGetFootprints().empty());
}

TEST(DynamicObjectBoxesTest, DropsAListStampedTooFarAheadOfTheClock) {
  const ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  const ros::Duration too_far_ahead(DynamicObjectBoxes::kMaxStampAheadOfClockS +
                                    0.1);

  EXPECT_EQ(boxes->AddObjectList(MakeObjectList(kNow + too_far_ahead)).outcome,
            ListOutcome::kStampedAheadOfClock);
  EXPECT_TRUE(boxes->UpdateAndGetFootprints().empty());
}

TEST(DynamicObjectBoxesTest, KeepsAListStampedAtTheStartOfTheTimeWindow) {
  const ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);

  EXPECT_EQ(
      boxes->AddObjectList(MakeObjectList(kNow - ros::Duration(kTimeWindowS)))
          .outcome,
      ListOutcome::kAdded);
  EXPECT_FALSE(boxes->UpdateAndGetFootprints().empty());
}

TEST(DynamicObjectBoxesTest, DropsAListStampedBeforeTheTimeWindow) {
  const ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  const ros::Duration too_late(kTimeWindowS + 0.1);

  EXPECT_EQ(boxes->AddObjectList(MakeObjectList(kNow - too_late)).outcome,
            ListOutcome::kStampedBeforeTimeWindow);
  EXPECT_TRUE(boxes->UpdateAndGetFootprints().empty());
}

// An unset stamp must not be reported as a list from before the reset.
TEST(DynamicObjectBoxesTest, DropsAnUnstampedListAsBeforeTheTimeWindow) {
  const ros::Time clock_time = kNow;
  const std::unique_ptr<DynamicObjectBoxes> boxes = MakeBoxes(clock_time);
  boxes->Reset();

  EXPECT_EQ(boxes->AddObjectList(MakeObjectList(ros::Time())).outcome,
            ListOutcome::kStampedBeforeTimeWindow);
}

TEST(ToFootprintMarkersTest, OutlinesEveryFootprintAfterADeleteAll) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();
  (void)tracker->AddReadingsAndGetFootprints(
      {MakeReading(3, 0.0, 0.0, kNow - ros::Duration(0.5))}, kNow);

  const visualization_msgs::MarkerArray markers = ToFootprintMarkers(
      tracker->AddReadingsAndGetFootprints(
          {MakeReading(3, 1.0, 0.0), MakeReading(8, 6.0, 0.0)}, kNow),
      "map", kNow);

  ASSERT_EQ(markers.markers.size(), 3U);
  EXPECT_EQ(markers.markers[0].action, visualization_msgs::Marker::DELETEALL);
  const visualization_msgs::Marker& first_outline = markers.markers[1];
  EXPECT_EQ(first_outline.action, visualization_msgs::Marker::ADD);
  EXPECT_EQ(first_outline.type, visualization_msgs::Marker::LINE_LIST);
  EXPECT_EQ(first_outline.header.frame_id, "map");
  EXPECT_EQ(first_outline.header.stamp, kNow);
  EXPECT_EQ(first_outline.id, 3);
  EXPECT_EQ(markers.markers[2].id, 8);
  // Two points per edge: four edges for each of the two boxes of object 3.
  EXPECT_EQ(first_outline.points.size(), 16U);
  EXPECT_EQ(markers.markers[2].points.size(), 8U);
}

TEST(ToFootprintMarkersTest, DropsTheOutlineOfAForgottenObject) {
  const std::unique_ptr<DynamicObjectTracker> tracker = MakeTracker();
  (void)tracker->AddReadingsAndGetFootprints({MakeReading(3, 0.0, 0.0)}, kNow);
  const ros::Time after_the_window = kNow + ros::Duration(kTimeWindowS + 0.1);

  const visualization_msgs::MarkerArray markers = ToFootprintMarkers(
      tracker->AddReadingsAndGetFootprints({}, after_the_window), "map",
      after_the_window);

  ASSERT_EQ(markers.markers.size(), 1U);
  EXPECT_EQ(markers.markers[0].action, visualization_msgs::Marker::DELETEALL);
}

BoundedPolygons::Polygon MakePolygon(
    std::initializer_list<std::pair<float, float>> ring) {
  BoundedPolygons::Polygon polygon;
  for (const auto& [x, y] : ring) {
    boost::geometry::append(polygon.outer(), BoundedPolygons::BoostPoint(x, y));
  }
  return polygon;
}

// The bounding box of both polygons is x 0 to 11, y 0 to 4.
BoundedPolygons MakeTriangleAndSquare() {
  BoundedPolygons::Polygons polygons;
  polygons.push_back(
      MakePolygon({{0.0F, 0.0F}, {0.0F, 4.0F}, {4.0F, 0.0F}, {0.0F, 0.0F}}));
  polygons.push_back(MakePolygon({{10.0F, 0.0F},
                                  {10.0F, 1.0F},
                                  {11.0F, 1.0F},
                                  {11.0F, 0.0F},
                                  {10.0F, 0.0F}}));
  return BoundedPolygons(std::move(polygons));
}

TEST(BoundedPolygonsTest, HoldsAPointInsideAnyPolygon) {
  EXPECT_TRUE(MakeTriangleAndSquare().IsInside(openvdb::Vec3d(1.0, 1.0, 0.0)));
  EXPECT_TRUE(MakeTriangleAndSquare().IsInside(openvdb::Vec3d(10.5, 0.5, 0.0)));
}

// x 2 lies on the first square's edge and inside the second square.
TEST(BoundedPolygonsTest, HoldsAPointOnOneEdgeInsideAnOverlappingPolygon) {
  BoundedPolygons::Polygons squares;
  squares.push_back(MakePolygon(
      {{0.0F, 0.0F}, {0.0F, 1.0F}, {2.0F, 1.0F}, {2.0F, 0.0F}, {0.0F, 0.0F}}));
  squares.push_back(MakePolygon(
      {{1.0F, 0.0F}, {1.0F, 1.0F}, {3.0F, 1.0F}, {3.0F, 0.0F}, {1.0F, 0.0F}}));

  EXPECT_TRUE(BoundedPolygons(std::move(squares))
                  .IsInside(openvdb::Vec3d(2.0, 0.5, 0.0)));
}

// The BoundedPolygons constructor must close an open ring.
TEST(BoundedPolygonsTest, HoldsAPointInsideAnOpenRing) {
  BoundedPolygons::Polygons polygons;
  polygons.push_back(
      MakePolygon({{0.0F, 0.0F}, {0.0F, 1.0F}, {1.0F, 1.0F}, {1.0F, 0.0F}}));

  EXPECT_TRUE(BoundedPolygons(std::move(polygons))
                  .IsInside(openvdb::Vec3d(0.5, 0.5, 0.0)));
}

TEST(BoundedPolygonsTest, LeavesOutAPointBetweenThePolygons) {
  EXPECT_FALSE(MakeTriangleAndSquare().IsInside(openvdb::Vec3d(7.0, 0.5, 0.0)));
  EXPECT_FALSE(MakeTriangleAndSquare().IsInside(openvdb::Vec3d(3.0, 3.0, 0.0)));
}

TEST(BoundedPolygonsTest, LeavesOutAPointOutsideTheBoundingBox) {
  EXPECT_FALSE(
      MakeTriangleAndSquare().IsInside(openvdb::Vec3d(12.0, 0.5, 0.0)));
}

TEST(BoundedPolygonsTest, IgnoresTheHeightOfThePoint) {
  EXPECT_TRUE(
      MakeTriangleAndSquare().IsInside(openvdb::Vec3d(1.0, 1.0, 100.0)));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_dynamic_object_tracker");
  return RUN_ALL_TESTS();
}
