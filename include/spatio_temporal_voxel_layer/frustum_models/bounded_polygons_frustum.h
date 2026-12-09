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

#ifndef SPATIO_TEMPORAL_VOXEL_LAYER_FRUSTUM_MODELS_BOUNDED_POLYGONS_FRUSTUM_H_
#define SPATIO_TEMPORAL_VOXEL_LAYER_FRUSTUM_MODELS_BOUNDED_POLYGONS_FRUSTUM_H_

#include <algorithm>
#include <utility>
#include <vector>

#include "boost/geometry.hpp"
#include "boost/geometry/geometries/box.hpp"
#include "spatio_temporal_voxel_layer/dynamic_obstacle_reading.hpp"
#include "spatio_temporal_voxel_layer/frustum_models/clearing_frustum.h"

namespace geometry {

// A point is inside when the x and y of the point fall inside any polygon of
// polygons_.
// polygons_ may overlap, which a boost multi_polygon does not allow.
class BoundedPolygons : public IClearingFrustum {
 public:
  using Polygon = DynamicObstacleReading::Polygon;
  using BoostPoint = DynamicObstacleReading::BoostPoint;
  using Polygons = std::vector<Polygon>;

  explicit BoundedPolygons(Polygons polygons) : polygons_(std::move(polygons)) {
    boost::geometry::assign_inverse(bounding_box_);
    for (Polygon& polygon : polygons_) {
      // within() needs closed rings in the order the boost polygon type sets.
      boost::geometry::correct(polygon);
      boost::geometry::expand(bounding_box_,
                              boost::geometry::return_envelope<Box>(polygon));
    }
  }

  [[nodiscard]] bool IsInside(const openvdb::Vec3d& point) const override {
    const BoostPoint boost_point{static_cast<float>(point[0]),
                                 static_cast<float>(point[1])};
    return boost::geometry::within(boost_point, bounding_box_) &&
           std::any_of(polygons_.begin(), polygons_.end(),
                       [&boost_point](const Polygon& polygon) {
                         return boost::geometry::within(boost_point, polygon);
                       });
  }

 private:
  using Box = boost::geometry::model::box<BoostPoint>;

  Polygons polygons_;
  Box bounding_box_;
};

}  // namespace geometry

#endif  // SPATIO_TEMPORAL_VOXEL_LAYER_FRUSTUM_MODELS_BOUNDED_POLYGONS_FRUSTUM_H_
