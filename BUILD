load("@hedron_compile_commands//:refresh_compile_commands.bzl", "refresh_compile_commands")
load("@package_metadata//licenses/rules:license.bzl", "license")
load("@package_metadata//rules:package_metadata.bzl", "package_metadata")
load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_import", "cc_library")
load(
    "//build_rules/ros:defs.bzl",
    "cc_ros_dynamic_reconfigure",
    "cc_ros_interface",
    "cc_ros_test",
    "ros_dynamic_reconfigure",
    "ros_interface",
)

package(default_package_metadata = [":package_info"])

license(
    name = "license",
    kind = "@package_metadata//licenses/spdx:LGPL-2.1-or-later",
    text = "LICENSE",
)

package_metadata(
    name = "package_info",
    attributes = [":license"],
    purl = "pkg:github/SteveMacenski/spatio_temporal_voxel_layer@5e06daf8983f3b0363cddec4a103d320da3b9d9a",
)

refresh_compile_commands(
    name = "refresh_compile_commands",
    targets = {
        ":all": "",
    },
)

ros_interface(
    name = "spatio_temporal_voxel_layer",
    srcs = glob([
        "srv/*",
    ]),
    visibility = ["//third_party/rosbridge_suite:__pkg__"],
    deps = [
        "//third_party/ros:geometry_msgs",
        "//third_party/ros:std_msgs",
    ],
)

cc_ros_interface(
    name = "cc_spatio_temporal_voxel_layer",
    visibility = [
        "//ROS/external/navigation:__subpackages__",
    ],
    deps = [":spatio_temporal_voxel_layer"],
)

ros_dynamic_reconfigure(
    name = "spatio_temporal_voxel_layer_cfg",
    src = "cfg/SpatioTemporalVoxelLayer.cfg",
    pkg_override = "spatio_temporal_voxel_layer",
)

cc_ros_dynamic_reconfigure(
    name = "cc_spatio_temporal_voxel_layer_cfg",
    dep = ":spatio_temporal_voxel_layer_cfg",
)

ros_dynamic_reconfigure(
    name = "noise_filter_cfg",
    src = "cfg/NoiseFilter.cfg",
    pkg_override = "spatio_temporal_voxel_layer",
)

cc_ros_dynamic_reconfigure(
    name = "cc_noise_filter_cfg",
    dep = ":noise_filter_cfg",
)

# Dynamically linked shared library for the STVL costmap plugin.
# Built from in-tree source; the sibling open-source repo mirrors this code.
# Uses cc_binary(linkshared) instead of ros_plugin for LGPL 2.1 compliance.
cc_binary(
    name = "libspatio_temporal_voxel_layer.so",
    srcs = [
        "src/class_map_builder.cpp",
        "src/dynamic_object_boxes.cpp",
        "src/dynamic_object_tracker.cpp",
        "src/dynamic_obstacle_tracker.cpp",
        "src/filter_factory.cpp",
        "src/frustum_factory.cpp",
        "src/frustum_models/depth_camera_frustum.cpp",
        "src/frustum_models/footprint_clearing_prism.cpp",
        "src/frustum_models/footprint_frustum.cpp",
        "src/frustum_models/inter_sensor_decay_prism.cpp",
        "src/frustum_models/three_dimensional_lidar_frustum.cpp",
        "src/indexed_param_keys.cpp",
        "src/measurement_buffer.cpp",
        "src/noise_filter.cpp",
        "src/robot_motion_reading.cpp",
        "src/robot_motion_tracker.cpp",
        "src/spatio_temporal_voxel_grid.cpp",
        "src/spatio_temporal_voxel_layer.cpp",
        "src/vdb2pc.cpp",
        "src/voxel_class.cpp",
    ] + glob([
        "include/spatio_temporal_voxel_layer/**/*.h",
        "include/spatio_temporal_voxel_layer/**/*.hpp",
    ]),
    copts = ["-DBEAR_COSTMAP_PARENT_NH"],
    includes = ["include"],
    linkshared = True,
    visibility = ["//visibility:public"],
    deps = [
        ":cc_noise_filter_cfg",
        ":cc_spatio_temporal_voxel_layer",
        ":cc_spatio_temporal_voxel_layer_cfg",
        "//ROS/bearlib",
        "//ROS/external/navigation/costmap_2d",
        "//ROS/multi_robot/public:cc_msgs",
        "//ROS/pennybot_perception/obstacle_detector:cc_obstacle_detector_msgs",
        "//bear_msgs:cc_bear_msgs",
        "//third_party/pcl:common",
        "//third_party/pcl:filters",
        "//third_party/ros:cc_sensor_msgs",
        "//third_party/ros:cc_sensor_msgs_lib",
        "//third_party/ros:cc_visualization_msgs",
        "//third_party/ros:roscpp",
        "@geometry//:tf",
        "@laser_geometry",
        "@openvdb",
        "@perception_pcl//:pcl_conversions",
        "@ros_comm_msgs//:cc_std_srvs",
        "@ros_geometry2//:tf2_geometry_msgs",
        "@ros_geometry2//:tf2_sensor_msgs",
    ],
)

# Header-only library so the headers propagate correctly to downstream
# targets (cc_import's hdrs/includes don't propagate reliably). Also
# re-exports transitive compile-time deps that STVL headers need.
cc_library(
    name = "spatio_temporal_voxel_layer_hdrs",
    hdrs = glob([
        "include/spatio_temporal_voxel_layer/**/*.h",
        "include/spatio_temporal_voxel_layer/**/*.hpp",
    ]),
    includes = ["include"],
    visibility = ["//visibility:public"],
    deps = [
        ":cc_noise_filter_cfg",
        ":cc_spatio_temporal_voxel_layer",
        ":cc_spatio_temporal_voxel_layer_cfg",
        "//ROS/bearlib",
        "//ROS/external/navigation/costmap_2d",
        "//ROS/multi_robot/public:cc_msgs",
        "//ROS/pennybot_perception/obstacle_detector:cc_obstacle_detector_msgs",
        "//bear_msgs:cc_bear_msgs",
        "//third_party/pcl:common",
        "//third_party/pcl:filters",
        "//third_party/ros:cc_sensor_msgs",
        "//third_party/ros:cc_sensor_msgs_lib",
        "//third_party/ros:cc_visualization_msgs",
        "//third_party/ros:roscpp",
        "@geometry//:tf",
        "@laser_geometry",
        "@openvdb",
        "@perception_pcl//:pcl_conversions",
        "@ros_comm_msgs//:cc_std_srvs",
        "@ros_geometry2//:tf2_geometry_msgs",
        "@ros_geometry2//:tf2_sensor_msgs",
    ],
)

# cc_import wrapper so downstream targets can depend on the .so via deps.
cc_import(
    name = "spatio_temporal_voxel_layer_plugin",
    shared_library = ":libspatio_temporal_voxel_layer.so",
    visibility = ["//visibility:public"],
    deps = [":spatio_temporal_voxel_layer_hdrs"],
)

cc_library(
    name = "test_utils",
    testonly = True,
    srcs = ["test/test_utils.cpp"],
    hdrs = ["test/test_utils.h"],
    includes = ["."],
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "//bear_msgs:cc_bear_msgs",
        "//third_party/ros:cc_geometry_msgs",
        "//third_party/ros:cc_sensor_msgs",
        "//third_party/ros:cc_sensor_msgs_lib",
        "//third_party/ros:roscpp",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_filter_factory",
    size = "small",
    srcs = ["test/test_filter_factory.cpp"],
    launch_file = "test/test_filter_factory.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@perception_pcl//:pcl_conversions",
    ],
)

cc_ros_test(
    name = "test_footprint_clearing_prism",
    size = "small",
    srcs = ["test/test_footprint_clearing_prism.cpp"],
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "@gtests//:gtest",
    ],
)

cc_ros_test(
    name = "test_indexed_param_keys",
    size = "small",
    srcs = ["test/test_indexed_param_keys.cpp"],
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "@gtests//:gtest",
    ],
)

cc_ros_test(
    name = "test_inter_sensor_decay_prism",
    size = "small",
    srcs = ["test/test_inter_sensor_decay_prism.cpp"],
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "@gtests//:gtest",
    ],
)

cc_ros_test(
    name = "test_footprint_frustum",
    size = "small",
    srcs = ["test/test_footprint_frustum.cpp"],
    launch_file = "test/test_footprint_frustum.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "@gtests//:gtest",
    ],
)

cc_ros_test(
    name = "test_dynamic_obstacle_tracker",
    size = "small",
    srcs = ["test/test_dynamic_obstacle_tracker.cpp"],
    launch_file = "test/test_dynamic_obstacle_tracker.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "//third_party/ros:roscpp",
        "@eigen",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_robot_motion_tracker",
    size = "small",
    srcs = ["test/test_robot_motion_tracker.cpp"],
    launch_file = "test/test_robot_motion_tracker.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "//ROS/multi_robot/public:cc_msgs",
        "//third_party/ros:roscpp",
        "@eigen",
        "@gtests//:gtest",
    ],
)

cc_ros_test(
    name = "test_dynamic_object_tracker",
    size = "small",
    srcs = ["test/test_dynamic_object_tracker.cpp"],
    launch_file = "test/test_dynamic_object_tracker.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "//bear_msgs:cc_bear_msgs",
        "//third_party/ros:cc_visualization_msgs",
        "//third_party/ros:roscpp",
        "@eigen",
        "@gtests//:gtest",
        "@openvdb",
        "@ros_geometry2//:tf2",
        "@ros_geometry2//:tf2_geometry_msgs",
    ],
)

cc_ros_test(
    name = "test_circle_frustum",
    size = "small",
    srcs = ["test/test_circle_frustum.cpp"],
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "@eigen",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_polygon_frustum",
    size = "small",
    srcs = ["test/test_polygon_frustum.cpp"],
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "@eigen",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_frustum_factory",
    size = "small",
    srcs = ["test/test_frustum_factory.cpp"],
    launch_file = "test/test_frustum_factory.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
    ],
)

cc_ros_test(
    name = "test_update_last_readings",
    size = "small",
    srcs = ["test/test_update_last_readings.cpp"],
    launch_file = "test/test_update_last_readings.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_frustum_visualization",
    size = "small",
    srcs = ["test/test_frustum_visualization.cpp"],
    launch_file = "test/test_frustum_visualization.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_is_point_in_frustums",
    size = "small",
    srcs = ["test/test_is_point_in_frustums.cpp"],
    launch_file = "test/test_is_point_in_frustums.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_decay_pass",
    size = "small",
    srcs = ["test/test_decay_pass.cpp"],
    launch_file = "test/test_decay_pass.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_check_box",
    size = "small",
    srcs = ["test/test_check_box.cpp"],
    launch_file = "test/test_check_box.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_mark_snapping",
    size = "small",
    srcs = ["test/test_mark_snapping.cpp"],
    launch_file = "test/test_mark_snapping.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_class_persistence",
    size = "small",
    srcs = ["test/test_class_persistence.cpp"],
    launch_file = "test/test_class_persistence.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@eigen",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_hit_streak_gates",
    size = "small",
    srcs = ["test/test_hit_streak_gates.cpp"],
    launch_file = "test/test_hit_streak_gates.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_measurement_buffer",
    size = "small",
    srcs = ["test/test_measurement_buffer.cpp"],
    launch_file = "test/test_measurement_buffer.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:cc_geometry_msgs",
        "//third_party/ros:cc_sensor_msgs",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
        "@ros_geometry2//:tf2_ros",
    ],
)

cc_ros_test(
    name = "test_layer_voxel_class_params",
    size = "small",
    srcs = ["test/test_layer_voxel_class_params.cpp"],
    data = ["test/test_layer_voxel_class_params.yaml"],
    launch_file = "test/test_layer_voxel_class_params.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//ROS/external/navigation/costmap_2d",
        "//bear_msgs:cc_bear_msgs",
        "//third_party/ros:cc_visualization_msgs",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@ros_comm_msgs//:cc_std_srvs",
    ],
)

cc_ros_test(
    name = "test_clear_class_voxels_service",
    size = "small",
    srcs = ["test/test_clear_class_voxels_service.cpp"],
    launch_file = "test/test_clear_class_voxels_service.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        "//bear_msgs:cc_bear_msgs",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_class_publish_and_clear",
    size = "small",
    srcs = ["test/test_class_publish_and_clear.cpp"],
    launch_file = "test/test_class_publish_and_clear.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_class_map",
    size = "small",
    srcs = ["test/test_class_map.cpp"],
    launch_file = "test/test_class_map.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//bear_msgs:cc_bear_msgs",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_blind_spot_integration",
    size = "small",
    srcs = ["test/test_blind_spot_integration.cpp"],
    launch_file = "test/test_blind_spot_integration.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_check_blind_spot_service",
    size = "small",
    srcs = ["test/test_check_blind_spot_service.cpp"],
    launch_file = "test/test_check_blind_spot_service.test",
    deps = [
        ":cc_spatio_temporal_voxel_layer",
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "test_clear_robot_footprint_service",
    size = "small",
    srcs = ["test/test_clear_robot_footprint_service.cpp"],
    launch_file = "test/test_clear_robot_footprint_service.test",
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
    ],
)

cc_ros_test(
    name = "bench_voxel_size",
    size = "medium",
    srcs = ["test/bench_voxel_size.cpp"],
    launch_file = "test/bench_voxel_size.test",
    tags = ["manual"],
    deps = [
        ":spatio_temporal_voxel_layer_plugin",
        ":test_utils",
        "//third_party/ros:roscpp",
        "@gtests//:gtest",
        "@openvdb",
        "@ros_geometry2//:tf2_geometry_msgs",
    ],
)
