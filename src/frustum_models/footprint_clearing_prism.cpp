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

#include "spatio_temporal_voxel_layer/frustum_models/footprint_clearing_prism.hpp"

#include <cmath>
#include <cstddef>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "bearlib/ros/param_loader.h"
#include "spatio_temporal_voxel_layer/indexed_param_keys.hpp"
#include "tf2/utils.h"
#include "visualization_msgs/Marker.h"

namespace geometry {
namespace {

using Point = FootprintClearingPrism::Point;

constexpr int kXCoord = 0;
constexpr int kYCoord = 1;

// Below this area a ring has no reliable winding direction.
constexpr double kMinRingArea = 1e-9;

// Loads the vertex ring written as "<prefix>1", "<prefix>2", ... An empty
// vector means the ring is not configured; std::nullopt means it is
// configured wrongly.
std::optional<std::vector<Point>> LoadPoints(ros::NodeHandle& nh,
                                             const std::string& prefix) {
  constexpr std::size_t kMaxIndexDigits = 9;
  const spatio_temporal_voxel_layer::IndexedKeyScan scan =
      spatio_temporal_voxel_layer::ScanIndexedKeys(nh, prefix, kMaxIndexDigits);
  if (scan.error.has_value()) {
    switch (*scan.error) {
      case spatio_temporal_voxel_layer::IndexedKeyError::kParamsUnreadable:
        ROS_ERROR_STREAM(
            "FootprintClearingPrism: could not list the "
            "parameters under "
            << scan.error_key
            << "; an empty ring here is indistinguishable from "
               "one that is not configured.");
        break;
      case spatio_temporal_voxel_layer::IndexedKeyError::kZeroPadded:
        ROS_ERROR_STREAM("FootprintClearingPrism: "
                         << scan.error_key
                         << " has a zero-padded vertex index; number the "
                            "vertices from 1 without padding.");
        break;
      case spatio_temporal_voxel_layer::IndexedKeyError::kTooManyDigits:
        ROS_ERROR_STREAM("FootprintClearingPrism: " << scan.error_key
                                                    << " has a vertex index "
                                                       "out of range.");
        break;
    }
    return std::nullopt;
  }
  if (scan.has_unindexed) {
    ROS_ERROR_STREAM("FootprintClearingPrism: "
                     << nh.getNamespace() << "/" << prefix
                     << " is set with no vertex index; number the vertices "
                        "from 1, as "
                     << prefix << "1.");
    return std::nullopt;
  }
  const std::set<int>& indices = scan.indices;

  if (indices.empty()) {
    return std::vector<Point>{};
  }
  const int last_vertex = *indices.rbegin();
  if (*indices.begin() != 1 ||
      static_cast<int>(indices.size()) != last_vertex) {
    ROS_ERROR_STREAM("FootprintClearingPrism: "
                     << nh.getNamespace() << "/" << prefix
                     << " vertices must be numbered consecutively from 1; "
                        "found "
                     << indices.size() << " of them, the highest being "
                     << last_vertex << ".");
    return std::nullopt;
  }

  std::vector<Point> points;
  points.reserve(indices.size());
  for (int i = 1; i <= last_vertex; ++i) {
    const std::string param_name = prefix + std::to_string(i);
    boost::optional<std::vector<double>> point =
        bear::lib::ros::LoadOptionalParam<std::vector<double>>(nh, param_name);
    if (!point.has_value() || point->size() != 2) {
      ROS_ERROR_STREAM("FootprintClearingPrism: " << nh.getNamespace() << "/"
                                                  << param_name
                                                  << " must be two numbers.");
      return std::nullopt;
    }
    points.emplace_back((*point)[kXCoord], (*point)[kYCoord]);
  }
  return points;
}

double SignedArea(const std::vector<Point>& points) {
  double sum = 0.0;
  for (std::size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
    sum += (points[j].x() * points[i].y()) - (points[i].x() * points[j].y());
  }
  return 0.5 * sum;
}

double Lerp(double from, double to, double fraction) {
  return from + ((to - from) * fraction);
}

}  // namespace

FootprintClearingPrism::FootprintClearingPrism(const Config& config,
                                               ros::NodeHandle nh)
    : config_(config), nh_(nh) {
  visualization_pub_ =
      nh_.advertise<visualization_msgs::MarkerArray>("visualization", 1, true);
}

std::optional<FootprintClearingPrism::Config>
FootprintClearingPrism::Config::Load(ros::NodeHandle& nh) {
  using bear::lib::ros::LoadOptionalParam;

  boost::optional<bool> enable = LoadOptionalParam<bool>(nh, "enable");
  if (!enable.has_value()) {
    return std::nullopt;
  }

  Config config;
  config.enable = *enable;
  config.publish_visualization =
      LoadOptionalParam<bool>(nh, "publish_visualization").value_or(true);

  if (!config.enable) {
    return config;
  }

  boost::optional<double> min_z = LoadOptionalParam<double>(nh, "min_z");
  boost::optional<double> max_z = LoadOptionalParam<double>(nh, "max_z");
  if (!min_z.has_value() || !max_z.has_value()) {
    ROS_ERROR(
        "FootprintClearingPrism: enabled prism requires both min_z and max_z");
    return std::nullopt;
  }
  config.min_z = *min_z;
  config.max_z = *max_z;

  std::optional<std::vector<Point>> footprint_points = LoadPoints(nh, "point");
  if (!footprint_points.has_value()) {
    return std::nullopt;
  }
  config.footprint_points = std::move(*footprint_points);

  std::optional<std::vector<Point>> top_footprint_points =
      LoadPoints(nh, "top_point");
  if (!top_footprint_points.has_value()) {
    return std::nullopt;
  }
  config.top_footprint_points = std::move(*top_footprint_points);

  if (!config.IsValid()) {
    return std::nullopt;
  }
  return config;
}

bool FootprintClearingPrism::Config::IsValid() const {
  if (!enable) {
    return true;
  }
  if (footprint_points.size() < 3) {
    ROS_ERROR(
        "FootprintClearingPrism: At least 3 points are required for the "
        "clearing polygon.");
    return false;
  }
  if (!(max_z > min_z)) {
    ROS_ERROR("FootprintClearingPrism: max_z must be greater than min_z.");
    return false;
  }
  if (!top_footprint_points.empty() &&
      top_footprint_points.size() != footprint_points.size()) {
    ROS_ERROR_STREAM(
        "FootprintClearingPrism: the top ring has "
        << top_footprint_points.size() << " points and the bottom ring has "
        << footprint_points.size()
        << "; each top_point<i> pairs with point<i>, so the counts must "
           "match.");
    return false;
  }
  return true;
}

std::unique_ptr<FootprintClearingPrism> FootprintClearingPrism::Create(
    const Config& config, ros::NodeHandle nh) {
  if (!config.IsValid()) {
    return nullptr;
  }
  std::unique_ptr<FootprintClearingPrism> prism(
      new FootprintClearingPrism(config, nh));
  if (!config.enable) {
    return prism;
  }
  if (!prism->SetFootprint(config.footprint_points,
                           config.top_footprint_points)) {
    ROS_ERROR("FootprintClearingPrism: Failed to set footprint points.");
    return nullptr;
  }
  return prism;
}

FootprintClearingPrism::~FootprintClearingPrism() = default;

bool FootprintClearingPrism::SetFootprint(
    const std::vector<Point>& points, const std::vector<Point>& top_points) {
  if (points.size() < 3) {
    ROS_ERROR(
        "FootprintClearingPrism: At least 3 points are required to set the "
        "clearing polygon.");
    return false;
  }
  if (!top_points.empty()) {
    if (top_points.size() != points.size()) {
      ROS_ERROR_STREAM("FootprintClearingPrism: the top ring has "
                       << top_points.size() << " points and the bottom ring "
                       << points.size() << "; the counts must match.");
      return false;
    }
    // boost::geometry::correct() flips a ring wound the wrong way; flipping
    // only one of the two would pair each bottom vertex with a different top
    // vertex and give the prism crossed sides.
    const double bottom_area = SignedArea(points);
    const double top_area = SignedArea(top_points);
    if (std::abs(bottom_area) < kMinRingArea ||
        std::abs(top_area) < kMinRingArea ||
        std::signbit(bottom_area) != std::signbit(top_area)) {
      ROS_ERROR(
          "FootprintClearingPrism: the top and bottom rings must both enclose "
          "an area and be listed in the same winding direction.");
      return false;
    }
  }

  // correct() closes an open ring by appending its first vertex and leaves an
  // already-closed ring alone, so two rings with equal input counts can come
  // out different sizes - which the index-paired walk in
  // IsInsideSlantedPrism() would read past.
  Polygon corrected_polygon;
  Polygon::ring_type& container = corrected_polygon.outer();
  container.insert(container.end(), points.begin(), points.end());
  boost::geometry::correct(corrected_polygon);

  Polygon corrected_top_polygon;
  Polygon::ring_type& top_container = corrected_top_polygon.outer();
  top_container.insert(top_container.end(), top_points.begin(),
                       top_points.end());
  boost::geometry::correct(corrected_top_polygon);

  if (!top_points.empty() && top_container.size() != container.size()) {
    ROS_ERROR_STREAM(
        "FootprintClearingPrism: the bottom ring closes to "
        << container.size() << " vertices and the top ring to "
        << top_container.size()
        << "; list both the same way, either closed or open, so the slanted "
           "sides pair up.");
    return false;
  }

  original_polygon_ = std::move(corrected_polygon);
  original_top_polygon_ = std::move(corrected_top_polygon);
  return true;
}

void FootprintClearingPrism::SetPosition(const geometry_msgs::Point& origin) {
  position_ = Eigen::Vector3d(origin.x, origin.y, origin.z);
}

void FootprintClearingPrism::SetOrientation(
    const geometry_msgs::Quaternion& quat) {
  yaw_ = tf2::getYaw(quat);
}

void FootprintClearingPrism::TransformModel() {
  const double x0 = position_.x();
  const double y0 = position_.y();

  constexpr int kInputDimensions = 2;
  constexpr int kOutputDimensions = 2;
  const double cos_yaw = std::cos(yaw_);
  const double sin_yaw = std::sin(yaw_);
  boost::geometry::strategy::transform::matrix_transformer<
      double, kInputDimensions, kOutputDimensions>
      rotate_and_translate(cos_yaw, -sin_yaw, x0, sin_yaw, cos_yaw, y0, 0, 0,
                           1);
  boost::geometry::transform(original_polygon_, current_polygon_,
                             rotate_and_translate);
  boost::geometry::transform(original_top_polygon_, current_top_polygon_,
                             rotate_and_translate);
}

bool FootprintClearingPrism::HasSlantedSides() const {
  // Not config_: a later one-argument SetFootprint() flattens a prism the
  // config declared slanted.
  return !original_top_polygon_.outer().empty();
}

bool FootprintClearingPrism::IsInsideSlantedPrism(
    double x, double y, double height_fraction) const {
  const Polygon::ring_type& bottom = current_polygon_.outer();
  const Polygon::ring_type& top = current_top_polygon_.outer();

  bool inside = false;
  for (std::size_t i = 0, j = bottom.size() - 1; i < bottom.size(); j = i++) {
    const double x_i = Lerp(bottom[i].x(), top[i].x(), height_fraction);
    const double y_i = Lerp(bottom[i].y(), top[i].y(), height_fraction);
    const double x_j = Lerp(bottom[j].x(), top[j].x(), height_fraction);
    const double y_j = Lerp(bottom[j].y(), top[j].y(), height_fraction);
    if ((y_i > y) != (y_j > y) &&
        x < (((x_j - x_i) * (y - y_i)) / (y_j - y_i)) + x_i) {
      inside = !inside;
    }
  }
  return inside;
}

bool FootprintClearingPrism::IsInside(const openvdb::Vec3d& point) const {
  if (!config_.enable) {
    return false;
  }
  if (point[2] < config_.min_z || point[2] > config_.max_z) {
    return false;
  }
  if (current_top_polygon_.outer().empty()) {
    return boost::geometry::within(Point(point[0], point[1]), current_polygon_);
  }
  const double height_fraction =
      (point[2] - config_.min_z) / (config_.max_z - config_.min_z);
  return IsInsideSlantedPrism(point[0], point[1], height_fraction);
}

void FootprintClearingPrism::PublishVisualization() const {
  const visualization_msgs::MarkerArray markers = BuildVisualizationMarkers();
  if (markers.markers.empty()) {
    return;
  }
  visualization_pub_.publish(markers);
}

visualization_msgs::MarkerArray
FootprintClearingPrism::BuildVisualizationMarkers() const {
  visualization_msgs::MarkerArray markers;
  if (!config_.enable || !config_.publish_visualization) {
    return markers;
  }

  const Polygon::ring_type& pts = current_polygon_.outer();
  if (pts.size() < 4) {
    ROS_DEBUG(
        "FootprintClearingPrism: polygon has %zu points (need at least 4), "
        "skipping visualization.",
        pts.size());
    return markers;
  }

  visualization_msgs::Marker& delete_all = markers.markers.emplace_back();
  delete_all.action = visualization_msgs::Marker::DELETEALL;

  visualization_msgs::Marker bottom;
  bottom.header.frame_id = "map";
  bottom.header.stamp = ros::Time::now();
  bottom.ns = nh_.getNamespace();
  bottom.id = 0;
  bottom.type = visualization_msgs::Marker::LINE_STRIP;
  bottom.action = visualization_msgs::Marker::ADD;
  bottom.scale.x = 0.03;
  bottom.pose.orientation.w = 1.0;
  bottom.color.r = 1.0f;
  bottom.color.g = 0.65f;
  bottom.color.a = 0.8f;

  visualization_msgs::Marker top = bottom;
  top.id = 1;

  visualization_msgs::Marker verticals = bottom;
  verticals.id = 2;
  verticals.type = visualization_msgs::Marker::LINE_LIST;

  // SetFootprint() rejects rings that do not correct to the same size, so
  // top_pts[i] pairs with pts[i].
  const Polygon::ring_type& top_pts =
      current_top_polygon_.outer().empty() ? pts : current_top_polygon_.outer();

  bottom.points.reserve(pts.size());
  top.points.reserve(pts.size());
  verticals.points.reserve(pts.size() * 2);

  for (std::size_t i = 0; i < pts.size(); ++i) {
    geometry_msgs::Point bottom_pt;
    bottom_pt.x = pts[i].x();
    bottom_pt.y = pts[i].y();
    bottom_pt.z = config_.min_z;
    bottom.points.push_back(bottom_pt);

    geometry_msgs::Point top_pt;
    top_pt.x = top_pts[i].x();
    top_pt.y = top_pts[i].y();
    top_pt.z = config_.max_z;
    top.points.push_back(top_pt);

    verticals.points.push_back(bottom_pt);
    verticals.points.push_back(top_pt);
  }

  markers.markers.push_back(bottom);
  markers.markers.push_back(top);
  markers.markers.push_back(verticals);
  return markers;
}

}  // namespace geometry
