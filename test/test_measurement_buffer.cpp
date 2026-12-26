/*********************************************************************
 *
 * Software License Agreement (LGPL 2.1)
 *
 *  Copyright (c) 2025-2026, Bear Robotics, Inc.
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

#include <geometry_msgs/Point.h>
#include <geometry_msgs/TransformStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "spatio_temporal_voxel_layer/frustum_factory.h"
#include "spatio_temporal_voxel_layer/measurement_buffer.hpp"
#include "spatio_temporal_voxel_layer/measurement_reading.h"
#include "spatio_temporal_voxel_layer/passthrough_filter.h"
#include "spatio_temporal_voxel_layer/voxel_class.hpp"
#include "test/test_utils.h"

namespace {

namespace test_utils = spatio_temporal_voxel_layer::test_utils;
using spatio_temporal_voxel_layer::PassthroughFilter;
using volume_grid::VoxelClass;

constexpr char kGlobalFrame[] = "map";
constexpr char kSourceName[] = "camera_source";
constexpr char kCliffSourceName[] = "gemini_down_cliff";
constexpr char kSensorFrame[] = "camera";
// Has only timed transforms, unlike kSensorFrame, so old stamps fail lookup.
constexpr char kMovingSensorFrame[] = "moving_camera";
constexpr double kSensorX = 1.0;
constexpr double kSensorY = 2.0;
constexpr std::size_t kSourceIndex = 2;
constexpr int kHitsToCreate = 3;
constexpr int kMissesToBreak = 2;
const ros::Time kCloudStamp(1.0);
// kMovingSensorFrame's TF covers only this window; an earlier stamp predates
// its TF data, so its lookup fails like one for data aged out of the cache.
const ros::Time kMovingTfStart(100.0);
const ros::Time kMovingTfEnd(101.0);
const ros::Time kStaleCloudStamp(50.0);

geometry_msgs::Point MakePoint(double x, double y, double z) {
  geometry_msgs::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

observation::HitStreakPolicy MakeHitStreakPolicy() {
  observation::HitStreakPolicy hit_streak_policy;
  hit_streak_policy.hits_to_create = kHitsToCreate;
  hit_streak_policy.misses_to_break = kMissesToBreak;
  return hit_streak_policy;
}

// Records the longest TF wait asked for, so a test can catch a blocking lookup
// without timing it against the wall clock. Every timed tf2_ros::Buffer call
// (canTransform, lookupTransform, transform) goes through one of these two.
class TimeoutRecordingTfBuffer : public tf2_ros::Buffer {
 public:
  using tf2_ros::Buffer::canTransform;

  bool canTransform(const std::string& target_frame,
                    const std::string& source_frame, const ros::Time& time,
                    const ros::Duration timeout,
                    std::string* errstr = nullptr) const override {
    longest_timeout_ = std::max(longest_timeout_, timeout);
    return tf2_ros::Buffer::canTransform(target_frame, source_frame, time,
                                         timeout, errstr);
  }

  bool canTransform(const std::string& target_frame,
                    const ros::Time& target_time,
                    const std::string& source_frame,
                    const ros::Time& source_time,
                    const std::string& fixed_frame, const ros::Duration timeout,
                    std::string* errstr = nullptr) const override {
    longest_timeout_ = std::max(longest_timeout_, timeout);
    return tf2_ros::Buffer::canTransform(target_frame, target_time,
                                         source_frame, source_time, fixed_frame,
                                         timeout, errstr);
  }

  ros::Duration longest_timeout() const { return longest_timeout_; }

 private:
  mutable ros::Duration longest_timeout_;
};

class MeasurementBufferTest : public ::testing::Test {
 protected:
  void SetUp() override {
    // A TransformListener sets this in production; without it tf2 logs an
    // error on every lookup that takes a timeout argument, even a zero one.
    tf_buffer_.setUsingDedicatedThread(true);
    geometry_msgs::TransformStamped sensor_in_map;
    sensor_in_map.header.frame_id = kGlobalFrame;
    sensor_in_map.header.stamp = kCloudStamp;
    sensor_in_map.child_frame_id = kSensorFrame;
    sensor_in_map.transform.translation.x = kSensorX;
    sensor_in_map.transform.translation.y = kSensorY;
    sensor_in_map.transform.rotation.w = 1.0;
    tf_buffer_.setTransform(sensor_in_map, "test", /*is_static=*/true);
  }

  std::unique_ptr<buffer::MeasurementBuffer> MakeBuffer(
      bool marking, bool clearing, VoxelClass voxel_class,
      const std::string& source_name = kSourceName,
      double observation_keep_time = 0.0,
      const std::string& sensor_frame = kSensorFrame,
      double min_obstacle_range = 0.0, double expected_update_rate = 0.0,
      FrustumFactoryFactory::FrustumFactory frustum_factory = {}) {
    // Zero keep time and rate: keep only the latest cloud, never check
    // staleness.
    return std::make_unique<buffer::MeasurementBuffer>(
        "/unused/points", source_name, observation_keep_time,
        expected_update_rate, /*obstacle_range=*/5.0, min_obstacle_range,
        tf_buffer_, kGlobalFrame, sensor_frame,
        /*tf_tolerance=*/0.1, /*decay_acceleration=*/0.0, marking, clearing,
        voxel_class, kSourceIndex, MakeHitStreakPolicy(),
        test_utils::kVoxelSize, std::make_unique<PassthroughFilter>(),
        /*enabled=*/true, /*clear_buffer_after_reading=*/false,
        frustum_factory);
  }

  static sensor_msgs::PointCloud2 MakeSensorCloud(
      const std::vector<geometry_msgs::Point>& points,
      const ros::Time& stamp = kCloudStamp) {
    sensor_msgs::PointCloud2 cloud = test_utils::MakePointCloud(points);
    cloud.header.frame_id = kSensorFrame;
    cloud.header.stamp = stamp;
    return cloud;
  }

  static std::vector<observation::MeasurementReading> MarkingReadingsOf(
      buffer::MeasurementBuffer& buffer) {
    std::vector<observation::MeasurementReading> readings;
    buffer.GetMarkingReadings(readings);
    return readings;
  }

  static std::vector<observation::MeasurementReading> ClearingReadingsOf(
      buffer::MeasurementBuffer& buffer) {
    std::vector<observation::MeasurementReading> readings;
    buffer.GetReadings(readings);
    return readings;
  }

  // ros::Time::now() needs a started node; the buffer stamps its updates.
  ros::NodeHandle nh_;
  TimeoutRecordingTfBuffer tf_buffer_;
};

TEST_F(MeasurementBufferTest, ReadingCarriesTheSourceVoxelClass) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/true, /*clearing=*/false, VoxelClass::kCliff);

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));

  const std::vector<observation::MeasurementReading> readings =
      MarkingReadingsOf(*buffer);
  ASSERT_EQ(readings.size(), 1u);
  EXPECT_EQ(readings[0]._voxel_class, VoxelClass::kCliff);
  EXPECT_TRUE(readings[0]._marking);
  EXPECT_FALSE(readings[0]._clearing);
  EXPECT_DOUBLE_EQ(readings[0]._origin.x, kSensorX);
  EXPECT_DOUBLE_EQ(readings[0]._origin.y, kSensorY);
}

// The grid, not the buffer, applies the minimum range, so the reading must
// carry it.
TEST_F(MeasurementBufferTest, ReadingCarriesTheSourceMinObstacleRange) {
  constexpr double kMinObstacleRange = 0.6;
  std::unique_ptr<buffer::MeasurementBuffer> buffer = MakeBuffer(
      /*marking=*/true, /*clearing=*/false, VoxelClass::kGeneric, kSourceName,
      /*observation_keep_time=*/0.0, kSensorFrame, kMinObstacleRange);

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));

  const std::vector<observation::MeasurementReading> readings =
      MarkingReadingsOf(*buffer);
  ASSERT_EQ(readings.size(), 1u);
  EXPECT_DOUBLE_EQ(readings[0]._min_obstacle_range_in_m, kMinObstacleRange);
}

// Two sources can share a sensor frame, so the reading must carry the source.
TEST_F(MeasurementBufferTest, ReadingCarriesSourceNameNotSensorFrame) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/true, /*clearing=*/false, VoxelClass::kGeneric,
                 kCliffSourceName);

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(1.0, 0.0, 0.0)}));

  const std::vector<observation::MeasurementReading> readings =
      MarkingReadingsOf(*buffer);
  ASSERT_EQ(readings.size(), 1u);
  EXPECT_EQ(readings[0]._source_name, kCliffSourceName);
}

TEST_F(MeasurementBufferTest, ReadingCarriesTheSourceIndexAndHitStreakPolicy) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/true, /*clearing=*/false, VoxelClass::kCliff);

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));

  const std::vector<observation::MeasurementReading> readings =
      MarkingReadingsOf(*buffer);
  ASSERT_EQ(readings.size(), 1u);
  EXPECT_EQ(readings[0]._source_index, kSourceIndex);
  EXPECT_EQ(readings[0]._hit_streak_policy.hits_to_create, kHitsToCreate);
  EXPECT_EQ(readings[0]._hit_streak_policy.misses_to_break, kMissesToBreak);
}

TEST_F(MeasurementBufferTest,
       ObservationsAreNumberedFromOneWhenReadForMarking) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/true, /*clearing=*/false, VoxelClass::kCliff);

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));
  ASSERT_EQ(MarkingReadingsOf(*buffer).size(), 1u);
  EXPECT_EQ(MarkingReadingsOf(*buffer)[0]._observation_sequence_number, 1u);

  // A zero keep time keeps only the newest cloud.
  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));
  ASSERT_EQ(MarkingReadingsOf(*buffer).size(), 1u);
  EXPECT_EQ(MarkingReadingsOf(*buffer)[0]._observation_sequence_number, 2u);
}

// An observation replaced before a read was never evaluated, so not a miss.
TEST_F(MeasurementBufferTest,
       AnObservationReplacedBeforeAMarkingReadIsNotNumbered) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/true, /*clearing=*/false, VoxelClass::kCliff);

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));
  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));

  const std::vector<observation::MeasurementReading> readings =
      MarkingReadingsOf(*buffer);
  ASSERT_EQ(readings.size(), 1u);
  EXPECT_EQ(readings[0]._observation_sequence_number, 1u);
}

// The clearing pass reads a marking source too; only marking may number.
TEST_F(MeasurementBufferTest, AClearingReadLeavesObservationsUnnumbered) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/true, /*clearing=*/true, VoxelClass::kCliff);

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));

  const std::vector<observation::MeasurementReading> clearing_readings =
      ClearingReadingsOf(*buffer);
  ASSERT_EQ(clearing_readings.size(), 1u);
  EXPECT_EQ(clearing_readings[0]._observation_sequence_number, 0u)
      << "a clearing read must not spend a sequence number";
  EXPECT_EQ(MarkingReadingsOf(*buffer)[0]._observation_sequence_number, 1u);
}

TEST_F(MeasurementBufferTest, AReadObservationKeepsItsNumberWhenReadAgain) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/true, /*clearing=*/false, VoxelClass::kCliff,
                 kSourceName, /*observation_keep_time=*/10.0);
  // The keep time is measured from the wall clock, so stamps must be fresh.
  const ros::Time now = ros::Time::now();

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}, now));
  ASSERT_EQ(MarkingReadingsOf(*buffer).size(), 1u);
  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.6, 0.0, 0.1)}, now));

  const std::vector<observation::MeasurementReading> readings =
      MarkingReadingsOf(*buffer);
  ASSERT_EQ(readings.size(), 2u)
      << "both observations are inside the keep time";
  EXPECT_EQ(readings[0]._observation_sequence_number, 2u)
      << "the newest observation is listed first";
  EXPECT_EQ(readings[1]._observation_sequence_number, 1u)
      << "a second read must not renumber the older observation";
}

// The callback runs on move_base's shared queue: a cloud that waited there past
// the TF cache must be dropped at once, not after a TF wait that blocks odom.
TEST_F(MeasurementBufferTest, ACloudOlderThanItsTfDataIsDroppedWithoutWaiting) {
  for (const ros::Time& stamp : {kMovingTfStart, kMovingTfEnd}) {
    geometry_msgs::TransformStamped moving_in_map;
    moving_in_map.header.frame_id = kGlobalFrame;
    moving_in_map.header.stamp = stamp;
    moving_in_map.child_frame_id = kMovingSensorFrame;
    moving_in_map.transform.rotation.w = 1.0;
    tf_buffer_.setTransform(moving_in_map, "test");
  }
  std::unique_ptr<buffer::MeasurementBuffer> buffer = MakeBuffer(
      /*marking=*/true, /*clearing=*/false, VoxelClass::kGeneric, kSourceName,
      /*observation_keep_time=*/0.0, kMovingSensorFrame);
  const auto moving_cloud = [](const ros::Time& stamp) {
    sensor_msgs::PointCloud2 cloud =
        MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}, stamp);
    cloud.header.frame_id = kMovingSensorFrame;
    return cloud;
  };
  // A cloud inside the TF window is kept, so only the stale stamp can make the
  // next one fail.
  buffer->BufferROSCloud(moving_cloud(kMovingTfStart + ros::Duration(0.5)));
  const std::vector<observation::MeasurementReading> kept =
      MarkingReadingsOf(*buffer);
  ASSERT_EQ(kept.size(), 1u);

  buffer->BufferROSCloud(moving_cloud(kStaleCloudStamp));

  const std::vector<observation::MeasurementReading> readings =
      MarkingReadingsOf(*buffer);
  ASSERT_EQ(readings.size(), 1u);
  EXPECT_EQ(readings[0]._observation_sequence_number,
            kept[0]._observation_sequence_number)
      << "the stale cloud must be dropped, leaving the earlier one";
  EXPECT_EQ(tf_buffer_.longest_timeout(), ros::Duration(0.0))
      << "no TF lookup may wait, or every callback queued behind it waits too";
}

// Sources that only clear skip the points, but not the bookkeeping.
TEST_F(MeasurementBufferTest, AClearingOnlyReadingCarriesTheCloudStamp) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/false, /*clearing=*/true, VoxelClass::kGeneric);

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));

  const std::vector<observation::MeasurementReading> readings =
      ClearingReadingsOf(*buffer);
  ASSERT_EQ(readings.size(), 1u);
  EXPECT_EQ(readings[0]._cloud->header.stamp, kCloudStamp);
  EXPECT_TRUE(readings[0]._cloud->data.empty());
}

TEST_F(MeasurementBufferTest, AClearingOnlyReadingLastsItsKeepTimeAndNoLonger) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/false, /*clearing=*/true, VoxelClass::kGeneric,
                 kSourceName, /*observation_keep_time=*/10.0);
  // The keep time is measured from the wall clock, so stamps must be fresh.
  const ros::Time now = ros::Time::now();

  buffer->BufferROSCloud(
      MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}, now - ros::Duration(60.0)));
  EXPECT_TRUE(ClearingReadingsOf(*buffer).empty());
  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}, now));
  EXPECT_EQ(ClearingReadingsOf(*buffer).size(), 1u);
}

TEST_F(MeasurementBufferTest, AClearingOnlySourceIsCurrentWhenItsCloudArrives) {
  std::unique_ptr<buffer::MeasurementBuffer> buffer =
      MakeBuffer(/*marking=*/false, /*clearing=*/true, VoxelClass::kGeneric,
                 kSourceName, /*observation_keep_time=*/0.0, kSensorFrame,
                 /*min_obstacle_range=*/0.0, /*expected_update_rate=*/1.0);
  ros::Duration(1.1).sleep();
  ASSERT_FALSE(buffer->UpdatedAtExpectedRate());

  buffer->BufferROSCloud(MakeSensorCloud({MakePoint(0.5, 0.0, 0.1)}));

  EXPECT_TRUE(buffer->UpdatedAtExpectedRate());
}

// The blind spot check asks the grid what each source saw last. A clearing-only
// source must move on with the camera, not stay at the first cloud's view.
TEST_F(MeasurementBufferTest, TheGridFollowsAClearingOnlySourceThatMoves) {
  ros::NodeHandle frustum_nh("/test_measurement_buffer/frustum");
  for (const ros::Time& stamp : {kMovingTfStart, kMovingTfEnd}) {
    geometry_msgs::TransformStamped moving_in_map;
    moving_in_map.header.frame_id = kGlobalFrame;
    moving_in_map.header.stamp = stamp;
    moving_in_map.child_frame_id = kMovingSensorFrame;
    moving_in_map.transform.translation.x =
        stamp == kMovingTfStart ? 0.0 : 10.0;
    moving_in_map.transform.rotation.w = 1.0;
    tf_buffer_.setTransform(moving_in_map, "test");
  }
  std::unique_ptr<buffer::MeasurementBuffer> buffer = MakeBuffer(
      /*marking=*/false, /*clearing=*/true, VoxelClass::kGeneric, kSourceName,
      /*observation_keep_time=*/0.0, kMovingSensorFrame,
      /*min_obstacle_range=*/0.0, /*expected_update_rate=*/0.0,
      FrustumFactoryFactory::CreateFrustumFactory(frustum_nh));
  const auto grid = test_utils::MakeTestGrid();
  const openvdb::Vec3d ahead_of_the_start(0.0, 0.0, 1.0);
  const openvdb::Vec3d ahead_of_the_end(10.0, 0.0, 1.0);

  buffer->BufferROSCloud(MakeSensorCloud({}, kMovingTfStart));
  grid->UpdateLastReadings(ClearingReadingsOf(*buffer).at(0));
  ASSERT_TRUE(grid->IsPointInLastSensorFrustums(ahead_of_the_start));

  buffer->BufferROSCloud(MakeSensorCloud({}, kMovingTfEnd));
  grid->UpdateLastReadings(ClearingReadingsOf(*buffer).at(0));

  EXPECT_FALSE(grid->IsPointInLastSensorFrustums(ahead_of_the_start))
      << "the camera has moved away, so this spot is blind now";
  EXPECT_TRUE(grid->IsPointInLastSensorFrustums(ahead_of_the_end));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_measurement_buffer");
  return RUN_ALL_TESTS();
}
