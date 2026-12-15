# iKalibr ROS2 Humble Port — Branch `g150/ros2-humble`

Port of the ROS1 (catkin) master branch to ROS2 Humble / ament_cmake for the
G150 offline calibration PoC. The port is split into four layers, each landing
as one commit on this branch:

| layer | scope | status |
|---|---|---|
| 1. packaging | `CMakeLists.txt` (catkin → ament_cmake), `package.xml` (format 3), `msg/` → separate `ikalibr_msgs` package | done |
| 2. read | `CalibDataManager` bag reading: `rosbag::Bag`/`View` → `rosbag2_cpp::Reader` (incl. mcap) | done — `src/calib/calib_data_manager.cpp` |
| 3. message | sensor data loaders: `rosbag::MessageInstance` → deserialized ROS2 messages (`sensor_msgs`, `cv::imdecode` for `CompressedImage`) | done for the PoC sensor types (`Imu`, `CompressedImage`, `PointCloud2`/PandarXT); remaining models fall through to a `Status` error |
| 4. entry | `exe/solver/main.cpp`: `ros::init` + ROS1 param server → `rclcpp` node | done — `rclcpp::init`, node `ikalibr_prog` with declared `config_path` parameter (empty falls back to `argv[1]`), `rclcpp::shutdown()` at exit |

## Guard convention

All original ROS1 code is *kept* in the sources behind
`#ifndef IKALIBR_ROS2 ... #endif`; the ROS2 build defines `IKALIBR_ROS2` in
`CMakeLists.txt` so those paths are compile-excluded. Master-branch behavior
on ROS1 is unaffected.

## Layer 1 notes (packaging)

* `add_definitions(-DIKALIBR_ROS2)` switches the guards; `IKALIBR_ENABLE_TOOLS`
  (default OFF) gates the ROS1-era tool executables (`bag_merge` etc.) which
  still use ROS1 APIs.
* The ROS2 `pcl_conversions` header pulls in all of `rclcpp` (and its
  rcl/rmw/rcutils closure) — `link_libraries(rclcpp::rclcpp)` is set globally
  and `include_directories(${rclcpp_INCLUDE_DIRS} ${pcl_conversions_INCLUDE_DIRS})`
  added.
* PCL on this platform is built with `std::shared_ptr` `Ptr` typedefs; the
  ROS1-era `boost::shared_ptr`/`boost::make_shared` usages route through the
  `IKALIBR_SHARED_PTR` / `IKALIBR_MAKE_SHARED` macros defined in
  `include/util/cloud_define.hpp`.
* `spdlog` is consumed header-only against the system external `libfmt`;
  the executable links `fmt::fmt` explicitly.
* `msg/LivoxCustomMsg.msg` + `msg/LivoxCustomPoint.msg` moved into the new
  `ikalibr_msgs` package (msg definitions need their own package under
  ament_cmake).
* `exe/solver/main.cpp` is a layer-1 *stub* entry: ROS-only calls are guarded
  out and the configure path is taken from `argv[1]`; the layer-4 entry
  replaces it with an rclcpp node.

## Layer 2/3 notes (read + message)

* `rosbag2_cpp::Reader` is forward-only: every counting pass reopens the
  reader (`MessageNumInTopic`), and the single dispatch pass in
  `LoadCalibData` iterates all bag messages, deserializing with
  `rclcpp::Serialization<T>` and dispatching on `bagMsg->topic_name`.
* The `begTime`..`endTime` window is checked on the **bag record time**
  (`bagMsg->time_stamp`), mirroring the ROS1 `rosbag::View` window
  semantics — NOT on the message header stamps (header stamps are the data
  timestamps the loaders use and can legitimately fall outside the window at
  the edges; e.g. each topic's first frame in the PoC bag has a header stamp
  before the record-time window start).
* Radar, RGBD and event dispatch is not wired yet (awaits their loaders'
  ROS2 unpack overloads); such topics are skipped in the dispatch pass.

## Vendored `thirdparty/veta`

The upstream `Unsigned-Long/veta` repository is gone from GitHub. The full
veta source (Shoulong Chen's vision metadata library) was recovered from
`OpenAskDragon/iKalibr-note` (commit `d4349fa1794d6550873722240945ad9705bd162d`,
vendor copy under its `thirdparty/veta`, fetched via ghfast.top proxy with
git SHA verification) and is vendored here as plain files; the old submodule
gitlink was removed. Build it into `thirdparty/veta-install` (see
`build_thirdparty.sh`). One local patch on the vendored copy: the install
export namespace is set to `veta::` so the target is `veta::veta` as
`CMakeLists.txt` consumes (upstream exports it un-namespaced).

Dependencies of veta: Eigen3, Sophus, cereal (all system-installed here).
