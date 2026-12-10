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
 * Author: Shivani Sivakumar (shivani.sivakumar@bearrobotics.ai)
 *********************************************************************/

#include <algorithm>
#include <cstddef>
#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "ros/ros.h"
#include "spatio_temporal_voxel_layer/frustum_models/footprint_clearing_prism.hpp"
#include "visualization_msgs/MarkerArray.h"

namespace geometry {
namespace {

using Config = FootprintClearingPrism::Config;
using Point = FootprintClearingPrism::Point;

geometry_msgs::Quaternion YawToQuaternion(double yaw) {
  geometry_msgs::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

Config MakeValidConfig() {
  Config config;
  config.enable = true;
  config.publish_visualization = false;
  config.min_z = 0.1;
  config.max_z = 1.0;
  config.footprint_points = {
      Point(0.0, 0.2),
      Point(0.4, 0.2),
      Point(0.4, -0.2),
      Point(0.0, -0.2),
  };
  return config;
}

Config MakeSlantedConfig() {
  Config config = MakeValidConfig();
  config.min_z = 0.4;
  config.max_z = 1.2;
  config.footprint_points = {
      Point(0.0, 0.2),
      Point(0.2951, 0.2),
      Point(0.2951, -0.2),
      Point(0.0, -0.2),
  };
  config.top_footprint_points = {
      Point(0.0, 0.2),
      Point(0.4181, 0.2),
      Point(0.4181, -0.2),
      Point(0.0, -0.2),
  };
  return config;
}

std::unique_ptr<FootprintClearingPrism> MakePlacedPrism(const Config& config,
                                                        ros::NodeHandle& nh,
                                                        double x, double y,
                                                        double yaw) {
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(config, nh);
  if (prism == nullptr) {
    return nullptr;
  }
  geometry_msgs::Point position;
  position.x = x;
  position.y = y;
  position.z = 0.0;
  prism->SetPosition(position);
  prism->SetOrientation(YawToQuaternion(yaw));
  prism->TransformModel();
  return prism;
}

TEST(FootprintClearingPrismTest, IsInsideRequiresHeightAndXYContainment) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(MakeValidConfig(), nh);
  ASSERT_NE(prism, nullptr);

  geometry_msgs::Point origin;
  origin.x = 0.0;
  origin.y = 0.0;
  origin.z = 0.0;
  prism->SetPosition(origin);
  prism->SetOrientation(YawToQuaternion(0.0));
  prism->TransformModel();

  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(0.2, 0.0, 0.5)));
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.2, 0.0, 1.1)));
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.2, 0.3, 0.5)));
}

TEST(FootprintClearingPrismTest, TransformModelTracksRobotYawAndTranslation) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(MakeValidConfig(), nh);
  ASSERT_NE(prism, nullptr);

  geometry_msgs::Point position;
  position.x = 5.0;
  position.y = -2.0;
  position.z = 0.0;
  prism->SetPosition(position);
  prism->SetOrientation(YawToQuaternion(M_PI / 2.0));
  prism->TransformModel();

  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(5.0, -1.8, 0.5)));
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(5.3, -2.0, 0.5)));
}

TEST(FootprintClearingPrismTest, LoadConfigFromParams) {
  ros::NodeHandle nh("/test_footprint_clearing_prism");
  nh.setParam("enable", true);
  nh.setParam("publish_visualization", false);
  nh.setParam("min_z", 0.0);
  nh.setParam("max_z", 1.2);
  nh.setParam("point1", std::vector<double>{0.0, 0.3});
  nh.setParam("point2", std::vector<double>{0.5, 0.2});
  nh.setParam("point3", std::vector<double>{0.5, -0.2});
  nh.setParam("point4", std::vector<double>{0.0, -0.3});

  std::optional<Config> config = FootprintClearingPrism::Config::Load(nh);
  ASSERT_TRUE(config.has_value());
  EXPECT_TRUE(config->enable);
  EXPECT_DOUBLE_EQ(config->min_z, 0.0);
  EXPECT_DOUBLE_EQ(config->max_z, 1.2);
  ASSERT_EQ(config->footprint_points.size(), 4U);
}

TEST(FootprintClearingPrismTest, DisabledPrismAlwaysReturnsFalse) {
  Config config = MakeValidConfig();
  config.enable = false;

  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(config, nh);
  ASSERT_NE(prism, nullptr);

  geometry_msgs::Point origin;
  origin.x = 0.0;
  origin.y = 0.0;
  origin.z = 0.0;
  prism->SetPosition(origin);
  prism->SetOrientation(YawToQuaternion(0.0));
  prism->TransformModel();

  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.2, 0.0, 0.5)));
}

TEST(FootprintClearingPrismTest, CreateReturnsNullptrForInvalidConfig) {
  Config config;
  config.enable = true;
  config.min_z = 1.0;
  config.max_z = 0.5;  // max_z < min_z is invalid.
  config.footprint_points = {
      Point(0.0, 0.2),
      Point(0.4, 0.2),
      Point(0.4, -0.2),
  };

  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(config, nh);
  EXPECT_EQ(prism, nullptr);
}

TEST(FootprintClearingPrismTest, ConfigWithFewerThanThreePointsIsInvalid) {
  Config config;
  config.enable = true;
  config.min_z = 0.0;
  config.max_z = 1.0;
  config.footprint_points = {
      Point(0.0, 0.0),
      Point(1.0, 0.0),
  };

  EXPECT_FALSE(config.IsValid());
}

TEST(FootprintClearingPrismTest, PointBelowMinZIsOutside) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(MakeValidConfig(), nh);
  ASSERT_NE(prism, nullptr);

  geometry_msgs::Point origin;
  origin.x = 0.0;
  origin.y = 0.0;
  origin.z = 0.0;
  prism->SetPosition(origin);
  prism->SetOrientation(YawToQuaternion(0.0));
  prism->TransformModel();

  // min_z in MakeValidConfig() is 0.1
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.2, 0.0, 0.05)));
}

TEST(FootprintClearingPrismTest, PointOutsidePolygonXYIsOutside) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(MakeValidConfig(), nh);
  ASSERT_NE(prism, nullptr);

  geometry_msgs::Point origin;
  origin.x = 0.0;
  origin.y = 0.0;
  origin.z = 0.0;
  prism->SetPosition(origin);
  prism->SetOrientation(YawToQuaternion(0.0));
  prism->TransformModel();

  // x = -0.1 is behind the polygon (which starts at x = 0.0)
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(-0.1, 0.0, 0.5)));
  // x = 0.5 is past the polygon (which ends at x = 0.4)
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.5, 0.0, 0.5)));
}

TEST(FootprintClearingPrismTest, SlantedSidesFollowTheHeightOfThePoint) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      MakePlacedPrism(MakeSlantedConfig(), nh, 0.0, 0.0, 0.0);
  ASSERT_NE(prism, nullptr);
  EXPECT_TRUE(prism->HasSlantedSides());

  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(0.29, 0.0, 0.4)));
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.30, 0.0, 0.4)));
  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(0.41, 0.0, 1.2)));
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.42, 0.0, 1.2)));

  // Halfway up the face is at 0.3566, midway between the two rings.
  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(0.35, 0.0, 0.8)));
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.36, 0.0, 0.8)));

  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.20, 0.25, 0.8)));
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(0.20, 0.0, 1.3)));
}

TEST(FootprintClearingPrismTest, SlantedPrismTracksRobotYawAndTranslation) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      MakePlacedPrism(MakeSlantedConfig(), nh, 5.0, -2.0, M_PI / 2.0);
  ASSERT_NE(prism, nullptr);

  // Yawed 90 deg, the robot's +x runs along world +y.
  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(5.0, -1.65, 0.8)));
  EXPECT_FALSE(prism->IsInside(openvdb::Vec3d(5.0, -1.64, 0.8)));
}

TEST(FootprintClearingPrismTest, OmittedTopRingKeepsVerticalSides) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      MakePlacedPrism(MakeValidConfig(), nh, 0.0, 0.0, 0.0);
  ASSERT_NE(prism, nullptr);
  EXPECT_FALSE(prism->HasSlantedSides());

  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(0.39, 0.0, 0.2)));
  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(0.39, 0.0, 0.9)));
}

TEST(FootprintClearingPrismTest, LoadConfigReadsTopPoints) {
  ros::NodeHandle nh("/test_footprint_clearing_prism_slanted");
  nh.setParam("enable", true);
  nh.setParam("publish_visualization", false);
  nh.setParam("min_z", 0.4);
  nh.setParam("max_z", 1.2);
  nh.setParam("point1", std::vector<double>{0.0, 0.2});
  nh.setParam("point2", std::vector<double>{0.2951, 0.2});
  nh.setParam("point3", std::vector<double>{0.2951, -0.2});
  nh.setParam("point4", std::vector<double>{0.0, -0.2});
  nh.setParam("top_point1", std::vector<double>{0.0, 0.2});
  nh.setParam("top_point2", std::vector<double>{0.4181, 0.2});
  nh.setParam("top_point3", std::vector<double>{0.4181, -0.2});
  nh.setParam("top_point4", std::vector<double>{0.0, -0.2});

  std::optional<Config> config = FootprintClearingPrism::Config::Load(nh);
  ASSERT_TRUE(config.has_value());
  ASSERT_EQ(config->footprint_points.size(), 4U);
  ASSERT_EQ(config->top_footprint_points.size(), 4U);
  EXPECT_DOUBLE_EQ(config->top_footprint_points[1].x(), 0.4181);
}

TEST(FootprintClearingPrismTest, MalformedTopPointIsRejected) {
  ros::NodeHandle nh("/test_footprint_clearing_prism_malformed_top");
  nh.setParam("enable", true);
  nh.setParam("publish_visualization", false);
  nh.setParam("min_z", 0.4);
  nh.setParam("max_z", 1.2);
  nh.setParam("point1", std::vector<double>{0.0, 0.2});
  nh.setParam("point2", std::vector<double>{0.2951, 0.2});
  nh.setParam("point3", std::vector<double>{0.2951, -0.2});
  nh.setParam("top_point1", std::vector<double>{0.0, 0.2, 0.9});

  EXPECT_FALSE(FootprintClearingPrism::Config::Load(nh).has_value());
}

TEST(FootprintClearingPrismTest, TopRingWithADifferentSizeIsInvalid) {
  Config config = MakeSlantedConfig();
  config.top_footprint_points.pop_back();

  EXPECT_FALSE(config.IsValid());
}

TEST(FootprintClearingPrismTest, TopRingWoundTheOtherWayIsRejected) {
  Config config = MakeSlantedConfig();
  std::reverse(config.top_footprint_points.begin(),
               config.top_footprint_points.end());

  // IsValid() only counts points; the winding is caught when the rings are
  // built, because correcting one of them would cross the prism's sides.
  EXPECT_TRUE(config.IsValid());
  ros::NodeHandle nh;
  EXPECT_EQ(FootprintClearingPrism::Create(config, nh), nullptr);
}

TEST(FootprintClearingPrismTest, DegenerateTopRingIsRejected) {
  Config config = MakeSlantedConfig();
  config.top_footprint_points = {
      Point(0.0, 0.0),
      Point(0.4181, 0.0),
      Point(0.2, 0.0),
      Point(0.1, 0.0),
  };

  ros::NodeHandle nh;
  EXPECT_EQ(FootprintClearingPrism::Create(config, nh), nullptr);
}

TEST(FootprintClearingPrismTest, WrongTypedTopPointIsRejected) {
  ros::NodeHandle nh("/test_footprint_clearing_prism_mistyped_top");
  nh.setParam("enable", true);
  nh.setParam("publish_visualization", false);
  nh.setParam("min_z", 0.4);
  nh.setParam("max_z", 1.2);
  nh.setParam("point1", std::vector<double>{0.0, 0.2});
  nh.setParam("point2", std::vector<double>{0.2951, 0.2});
  nh.setParam("point3", std::vector<double>{0.2951, -0.2});
  nh.setParam("point4", std::vector<double>{0.0, -0.2});
  nh.setParam("top_point1", std::string("0.0, 0.2"));

  EXPECT_FALSE(FootprintClearingPrism::Config::Load(nh).has_value());
}

TEST(FootprintClearingPrismTest, RingsThatCloseToDifferentSizesAreRejected) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(MakeSlantedConfig(), nh);
  ASSERT_NE(prism, nullptr);

  // The top ring already repeats its first vertex, so correct() closes only
  // the bottom one and the rings come out 5 and 4.
  const std::vector<Point> bottom = {Point(0.0, 0.2), Point(0.3, 0.2),
                                     Point(0.3, -0.2), Point(0.0, -0.2)};
  const std::vector<Point> closed_top = {Point(0.0, 0.2), Point(0.4, 0.2),
                                         Point(0.4, -0.2), Point(0.0, 0.2)};

  EXPECT_FALSE(prism->SetFootprint(bottom, closed_top));
}

TEST(FootprintClearingPrismTest,
     ReplacingASlantedPrismWithAVerticalOneDropsTheTop) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      MakePlacedPrism(MakeSlantedConfig(), nh, 0.0, 0.0, 0.0);
  ASSERT_NE(prism, nullptr);
  ASSERT_TRUE(prism->HasSlantedSides());

  const std::vector<Point> bottom = {Point(0.0, 0.2), Point(0.3, 0.2),
                                     Point(0.3, -0.2), Point(0.0, -0.2)};
  ASSERT_TRUE(prism->SetFootprint(bottom));
  prism->TransformModel();

  EXPECT_FALSE(prism->HasSlantedSides());
  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(0.29, 0.0, 0.4)));
  EXPECT_TRUE(prism->IsInside(openvdb::Vec3d(0.29, 0.0, 1.2)));
}

TEST(FootprintClearingPrismTest, MalformedBottomPointIsRejected) {
  ros::NodeHandle nh("~malformed_bottom_point");
  nh.setParam("enable", true);
  nh.setParam("min_z", 0.1);
  nh.setParam("max_z", 1.0);
  nh.setParam("point1", std::vector<double>{0.0});
  nh.setParam("point2", std::vector<double>{0.4, 0.2});
  nh.setParam("point3", std::vector<double>{0.0, -0.2});

  EXPECT_FALSE(FootprintClearingPrism::Config::Load(nh).has_value());
}

TEST(FootprintClearingPrismTest, SetFootprintRejectsMismatchedRingSizes) {
  ros::NodeHandle nh;
  std::unique_ptr<FootprintClearingPrism> prism =
      FootprintClearingPrism::Create(MakeValidConfig(), nh);
  ASSERT_NE(prism, nullptr);

  // Config::IsValid() covers the rings arriving together; the setter is
  // reachable on its own.
  const std::vector<Point> bottom = {Point(0.0, 0.2), Point(0.4, 0.2),
                                     Point(0.4, -0.2), Point(0.0, -0.2)};
  const std::vector<Point> top = {Point(0.0, 0.2), Point(0.5, 0.2),
                                  Point(0.5, -0.2)};

  EXPECT_FALSE(prism->SetFootprint(bottom, top));
}

// BuildVisualizationMarkers() returns DELETEALL, bottom ring, top ring, sides.
constexpr std::size_t kTopEdgeMarker = 2;

void ExpectTopEdgeRing(const visualization_msgs::MarkerArray& markers,
                       const std::vector<double>& expected_xs, double max_z) {
  ASSERT_GT(markers.markers.size(), kTopEdgeMarker);
  const visualization_msgs::Marker& top = markers.markers[kTopEdgeMarker];
  ASSERT_EQ(top.points.size(), expected_xs.size());
  for (std::size_t i = 0; i < expected_xs.size(); ++i) {
    EXPECT_DOUBLE_EQ(top.points[i].x, expected_xs[i]) << "vertex " << i;
    EXPECT_DOUBLE_EQ(top.points[i].z, max_z) << "vertex " << i;
  }
}

TEST(FootprintClearingPrismTest, PublishVisualizationWalksTheSlantedRings) {
  Config config = MakeSlantedConfig();
  config.publish_visualization = true;
  ros::NodeHandle nh("~slanted_visualization");
  std::unique_ptr<FootprintClearingPrism> prism =
      MakePlacedPrism(config, nh, /*x=*/0.0, /*y=*/0.0, /*yaw=*/0.0);
  ASSERT_NE(prism, nullptr);
  ASSERT_TRUE(prism->HasSlantedSides());

  ExpectTopEdgeRing(prism->BuildVisualizationMarkers(),
                    {0.0, 0.4181, 0.4181, 0.0, 0.0}, config.max_z);
}

TEST(FootprintClearingPrismTest, PublishVisualizationFallsBackToTheBottomRing) {
  Config config = MakeValidConfig();
  config.publish_visualization = true;
  ros::NodeHandle nh("~vertical_visualization");
  std::unique_ptr<FootprintClearingPrism> prism =
      MakePlacedPrism(config, nh, /*x=*/0.0, /*y=*/0.0, /*yaw=*/0.0);
  ASSERT_NE(prism, nullptr);
  ASSERT_FALSE(prism->HasSlantedSides());

  ExpectTopEdgeRing(prism->BuildVisualizationMarkers(),
                    {0.0, 0.4, 0.4, 0.0, 0.0}, config.max_z);
}

TEST(FootprintClearingPrismTest, TopRingWithAMissingFirstVertexIsRejected) {
  ros::NodeHandle nh("~top_ring_gap");
  nh.setParam("enable", true);
  nh.setParam("min_z", 0.4);
  nh.setParam("max_z", 1.2);
  nh.setParam("point1", std::vector<double>{0.0, 0.2});
  nh.setParam("point2", std::vector<double>{0.3, 0.2});
  nh.setParam("point3", std::vector<double>{0.3, -0.2});
  nh.setParam("point4", std::vector<double>{0.0, -0.2});
  // top_point1 deliberately absent.
  nh.setParam("top_point2", std::vector<double>{0.4, 0.2});
  nh.setParam("top_point3", std::vector<double>{0.4, -0.2});
  nh.setParam("top_point4", std::vector<double>{0.0, -0.2});

  EXPECT_FALSE(FootprintClearingPrism::Config::Load(nh).has_value());
}

TEST(FootprintClearingPrismTest, LongRingIsLoadedWhole) {
  constexpr int kVertices = 70;
  ros::NodeHandle nh("~long_ring");
  nh.setParam("enable", true);
  nh.setParam("min_z", 0.1);
  nh.setParam("max_z", 1.0);
  for (int i = 1; i <= kVertices; ++i) {
    const double angle = 2.0 * M_PI * (i - 1) / kVertices;
    nh.setParam("point" + std::to_string(i),
                std::vector<double>{std::cos(angle), std::sin(angle)});
  }

  const std::optional<Config> config = FootprintClearingPrism::Config::Load(nh);
  ASSERT_TRUE(config.has_value());
  EXPECT_EQ(config->footprint_points.size(),
            static_cast<std::size_t>(kVertices));
}

TEST(FootprintClearingPrismTest, MapValuedTopVertexIsRejected) {
  ros::NodeHandle nh("~map_valued_top_vertex");
  nh.setParam("enable", true);
  nh.setParam("min_z", 0.4);
  nh.setParam("max_z", 1.2);
  nh.setParam("point1", std::vector<double>{0.0, 0.2});
  nh.setParam("point2", std::vector<double>{0.3, 0.2});
  nh.setParam("point3", std::vector<double>{0.3, -0.2});
  nh.setParam("point4", std::vector<double>{0.0, -0.2});
  nh.setParam("top_point1/x", 0.0);
  nh.setParam("top_point1/y", 0.2);

  EXPECT_FALSE(FootprintClearingPrism::Config::Load(nh).has_value());
}

TEST(FootprintClearingPrismTest, TopVertexIndexOutOfRangeIsRejected) {
  ros::NodeHandle nh("~top_vertex_index_out_of_range");
  nh.setParam("enable", true);
  nh.setParam("min_z", 0.1);
  nh.setParam("max_z", 1.0);
  nh.setParam("point1", std::vector<double>{0.0, 0.2});
  nh.setParam("point2", std::vector<double>{0.3, 0.2});
  nh.setParam("point3", std::vector<double>{0.3, -0.2});
  // Past what the index conversion takes. On the top ring, where an empty
  // result loads as vertical sides instead of being caught as too few points.
  nh.setParam("top_point1234567890", std::vector<double>{0.9, 0.9});

  EXPECT_FALSE(FootprintClearingPrism::Config::Load(nh).has_value());
}

TEST(FootprintClearingPrismTest, ZeroPaddedTopVertexIndexIsRejected) {
  ros::NodeHandle nh("~zero_padded_top_vertex");
  nh.setParam("enable", true);
  nh.setParam("min_z", 0.1);
  nh.setParam("max_z", 1.0);
  nh.setParam("point1", std::vector<double>{0.0, 0.2});
  nh.setParam("point2", std::vector<double>{0.3, 0.2});
  nh.setParam("point3", std::vector<double>{0.3, -0.2});
  // Parses to the same index as top_point1.
  nh.setParam("top_point01", std::vector<double>{0.9, 0.9});

  EXPECT_FALSE(FootprintClearingPrism::Config::Load(nh).has_value());
}

TEST(FootprintClearingPrismTest, TopRingWrittenWithNoVertexIndexIsRejected) {
  ros::NodeHandle nh("~unindexed_top_ring");
  nh.setParam("enable", true);
  nh.setParam("min_z", 0.4);
  nh.setParam("max_z", 1.2);
  nh.setParam("point1", std::vector<double>{0.0, 0.2});
  nh.setParam("point2", std::vector<double>{0.3, 0.2});
  nh.setParam("point3", std::vector<double>{0.3, -0.2});
  nh.setParam("point4", std::vector<double>{0.0, -0.2});
  // The whole ring under one key, so no top_point<i> is found.
  nh.setParam("top_point", std::vector<double>{0.4, 0.2});

  EXPECT_FALSE(FootprintClearingPrism::Config::Load(nh).has_value());
}

}  // namespace
}  // namespace geometry

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_footprint_clearing_prism");
  return RUN_ALL_TESTS();
}
