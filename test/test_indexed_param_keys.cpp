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
 *********************************************************************/

#include <cstddef>
#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "ros/ros.h"
#include "spatio_temporal_voxel_layer/indexed_param_keys.hpp"

namespace spatio_temporal_voxel_layer {
namespace {

constexpr std::size_t kMaxDigits = 3;

TEST(ScanIndexedKeysTest, CollectsTheIndicesThatAreSet) {
  ros::NodeHandle nh("~collects");
  nh.setParam("point1", std::vector<double>{0.0, 0.0});
  nh.setParam("point3", std::vector<double>{1.0, 0.0});

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "point", kMaxDigits);

  ASSERT_FALSE(scan.error.has_value());
  EXPECT_EQ(scan.indices, (std::set<int>{1, 3}));
  EXPECT_FALSE(scan.has_unindexed);
}

TEST(ScanIndexedKeysTest, FindsAnEntryWrittenAsAMap) {
  ros::NodeHandle nh("~map_valued");
  // getParamNames() lists leaves, not the map key itself.
  nh.setParam("point2/x", 0.0);
  nh.setParam("point2/y", 0.2);

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "point", kMaxDigits);

  ASSERT_FALSE(scan.error.has_value());
  EXPECT_EQ(scan.indices, (std::set<int>{2}));
}

TEST(ScanIndexedKeysTest, ReportsThePrefixWrittenWithNoIndex) {
  ros::NodeHandle nh("~unindexed");
  nh.setParam("prism/enable", true);
  nh.setParam("prism2/enable", false);

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "prism", kMaxDigits);

  ASSERT_FALSE(scan.error.has_value());
  EXPECT_TRUE(scan.has_unindexed);
  EXPECT_EQ(scan.indices, (std::set<int>{2}));
}

TEST(ScanIndexedKeysTest, PrefixCarryingAScalarCountsAsUnindexed) {
  ros::NodeHandle nh("~scalar_prefix");
  nh.setParam("prism", false);

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "prism", kMaxDigits);

  ASSERT_FALSE(scan.error.has_value());
  EXPECT_TRUE(scan.has_unindexed);
  EXPECT_TRUE(scan.indices.empty());
}

TEST(ScanIndexedKeysTest, NonNumericSuffixIsADifferentParameter) {
  ros::NodeHandle nh("~non_numeric");
  nh.setParam("prismfoo/enable", false);
  nh.setParam("prism_note", std::string("not a namespace"));

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "prism", kMaxDigits);

  ASSERT_FALSE(scan.error.has_value());
  EXPECT_FALSE(scan.has_unindexed);
  EXPECT_TRUE(scan.indices.empty());
}

TEST(ScanIndexedKeysTest, ALongerPrefixDoesNotLeakIntoAShorterOne) {
  ros::NodeHandle nh("~prefix_isolation");
  nh.setParam("point1", std::vector<double>{0.0, 0.0});
  nh.setParam("top_point1", std::vector<double>{0.0, 0.0});
  nh.setParam("top_point2", std::vector<double>{1.0, 0.0});

  EXPECT_EQ(ScanIndexedKeys(nh, "point", kMaxDigits).indices,
            (std::set<int>{1}));
  EXPECT_EQ(ScanIndexedKeys(nh, "top_point", kMaxDigits).indices,
            (std::set<int>{1, 2}));
}

TEST(ScanIndexedKeysTest, ALoneZeroIsAnIndexAndNotPadding) {
  ros::NodeHandle nh("~lone_zero");
  nh.setParam("point0", std::vector<double>{0.0, 0.0});

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "point", kMaxDigits);

  ASSERT_FALSE(scan.error.has_value());
  EXPECT_EQ(scan.indices, (std::set<int>{0}));
}

TEST(ScanIndexedKeysTest, ZeroPaddedIndexIsNamed) {
  ros::NodeHandle nh("~padded");
  nh.setParam("point01", std::vector<double>{0.0, 0.0});

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "point", kMaxDigits);

  ASSERT_TRUE(scan.error.has_value());
  EXPECT_EQ(*scan.error, IndexedKeyError::kZeroPadded);
  EXPECT_EQ(scan.error_key, nh.getNamespace() + "/point01");
}

TEST(ScanIndexedKeysTest, PaddingIsNamedBeforeTheLengthCap) {
  ros::NodeHandle nh("~padded_and_long");
  nh.setParam("point0002", std::vector<double>{0.0, 0.0});

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "point", kMaxDigits);

  ASSERT_TRUE(scan.error.has_value());
  EXPECT_EQ(*scan.error, IndexedKeyError::kZeroPadded);
}

TEST(ScanIndexedKeysTest, IndexLongerThanTheCapIsNamed) {
  ros::NodeHandle nh("~too_long");
  nh.setParam("point1234", std::vector<double>{0.0, 0.0});

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "point", kMaxDigits);

  ASSERT_TRUE(scan.error.has_value());
  EXPECT_EQ(*scan.error, IndexedKeyError::kTooManyDigits);
  EXPECT_EQ(scan.error_key, nh.getNamespace() + "/point1234");
}

TEST(ScanIndexedKeysTest, TheConversionLimitCapsTheCallersLimit) {
  ros::NodeHandle nh("~beyond_stoi");
  nh.setParam("point1234567890", std::vector<double>{0.0, 0.0});

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "point", /*max_digits=*/40);

  ASSERT_TRUE(scan.error.has_value());
  EXPECT_EQ(*scan.error, IndexedKeyError::kTooManyDigits);
}

TEST(ScanIndexedKeysTest, AnEmptyNamespaceScansClean) {
  ros::NodeHandle nh("~nothing_set");

  const IndexedKeyScan scan = ScanIndexedKeys(nh, "point", kMaxDigits);

  ASSERT_FALSE(scan.error.has_value());
  EXPECT_TRUE(scan.indices.empty());
  EXPECT_FALSE(scan.has_unindexed);
}

}  // namespace
}  // namespace spatio_temporal_voxel_layer

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_indexed_param_keys");
  return RUN_ALL_TESTS();
}
