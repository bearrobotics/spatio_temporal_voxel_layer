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

#ifndef SPATIO_TEMPORAL_VOXEL_LAYER_INDEXED_PARAM_KEYS_HPP_
#define SPATIO_TEMPORAL_VOXEL_LAYER_INDEXED_PARAM_KEYS_HPP_

#include <cstddef>
#include <optional>
#include <set>
#include <string>

#include "ros/ros.h"

namespace spatio_temporal_voxel_layer {

enum class IndexedKeyError {
  kParamsUnreadable,
  // "<prefix>01" and "<prefix>1" parse to the same index, so one is dropped.
  kZeroPadded,
  kTooManyDigits,
};

struct IndexedKeyScan {
  std::set<int> indices;
  // True when the prefix is itself a parameter, or carries child keys, with
  // no index between.
  bool has_unindexed = false;
  std::optional<IndexedKeyError> error;
  // The key that set error, or the namespace for kParamsUnreadable.
  std::string error_key;
};

/**
 * @brief Collects the numeric suffixes of the keys set under @p prefix.
 *
 * Enumerating what is set beats probing "<prefix>1", "<prefix>2", ... until a
 * lookup misses: probing reads a gap in the numbering as the end of the list.
 * @p max_index_digits is capped at 9, the most std::stoi can convert.
 */
IndexedKeyScan ScanIndexedKeys(const ros::NodeHandle& nh,
                               const std::string& prefix,
                               std::size_t max_index_digits);

}  // namespace spatio_temporal_voxel_layer

#endif  // SPATIO_TEMPORAL_VOXEL_LAYER_INDEXED_PARAM_KEYS_HPP_
