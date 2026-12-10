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

#include "spatio_temporal_voxel_layer/indexed_param_keys.hpp"

#include <algorithm>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace spatio_temporal_voxel_layer {
namespace {

// std::stoi throws past this many digits.
constexpr std::size_t kConvertibleDigits = 9;

IndexedKeyScan Failure(IndexedKeyError error, std::string key) {
  IndexedKeyScan scan;
  scan.error = error;
  scan.error_key = std::move(key);
  return scan;
}

}  // namespace

IndexedKeyScan ScanIndexedKeys(const ros::NodeHandle& nh,
                               const std::string& prefix,
                               std::size_t max_index_digits) {
  std::vector<std::string> keys;
  if (!nh.getParamNames(keys)) {
    return Failure(IndexedKeyError::kParamsUnreadable, nh.getNamespace());
  }

  const std::size_t digit_cap = std::min(max_index_digits, kConvertibleDigits);
  const std::string key_prefix = nh.getNamespace() + "/" + prefix;
  IndexedKeyScan scan;
  for (const std::string& key : keys) {
    if (key.rfind(key_prefix, 0) != 0) {
      continue;
    }
    // getParamNames() lists leaves, so an entry written as a map arrives as
    // "<prefix><n>/<child>".
    const std::string rest = key.substr(key_prefix.size());
    const std::size_t slash = rest.find('/');
    const std::string digits =
        slash == std::string::npos ? rest : rest.substr(0, slash);
    if (digits.empty()) {
      scan.has_unindexed = true;
      continue;
    }
    // A suffix that is not a number names a different parameter, not an entry
    // whose index went wrong.
    if (digits.find_first_not_of("0123456789") != std::string::npos) {
      continue;
    }
    // Checked before the length cap so padding is reported as padding.
    if (digits.size() > 1 && digits.front() == '0') {
      return Failure(IndexedKeyError::kZeroPadded, key);
    }
    if (digits.size() > digit_cap) {
      return Failure(IndexedKeyError::kTooManyDigits, key);
    }
    scan.indices.insert(std::stoi(digits));
  }
  return scan;
}

}  // namespace spatio_temporal_voxel_layer
