# G150 售后在线标定 PoC（ROS2 Humble 原生）Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在已录 MCAP bag 上离线回放跑通 MINS + iKalibr 双链路，估计 AT128 + front_wide + front_narrow 三个外参（相对参考 IMU=base_link），产出对比报告。

**Architecture:** 全链路 ROS2 Humble 原生：MINS 以 ROS2 colcon 构建，`ros2 bag play` + `subscribe` 节点消费（源码零改动）；iKalibr 在 `src/iKalibr` 的 `g150/ros2-humble` 分支移植（四层分离：打包/读包/消息/入口），`rosbag2_cpp::Reader` + mcap 插件直读。Python 工具（配置生成/校验/对比）位于 `tools/`，上游 master 保持干净。

**Tech Stack:** ROS2 Humble（本机 /opt/ros/humble，含 rosbag2_py + rosbag2-storage-mcap）、Python ≥3.10（numpy/scipy/pyyaml/pytest）、C++17（ceres 2.2/sophus 1.22/pangolin 0.8/PCL）。

**Spec:** `docs/superpowers/specs/2026-12-10-g150-offline-calibration-poc-design.md`（设计与全部决策依据，随计划一起读）

## Global Constraints

- 全链路 ROS2 Humble；**禁止** ROS1/docker/rosbag1 中间格式进入管线。
- `src/MINS` master 零改动（colcon overlay 构建）；`src/iKalibr` 只在 `g150/ros2-humble` 分支改动，按四层分 commit（打包/读包/消息/入口）。
- 只估计 3 个目标外参：`lidar_front`、`cam_front_wide`、`cam_front_narrow`（相对参考 IMU）。相机内参固定（rational_polynomial 8 系数为权威，降阶拟合）；时间偏移固定（`OptTemporalParams: false`、`do_calib_dt: false`、`timeoffset: 0.0`）。
- T_base_imu = identity（用户确认 `/imu/data` 已完整重表达至 base_link）；校验脚本复核而非门禁。
- V1 关闭 GNSS 更新（MINS 无 gps 配置；`/fix` 仅校验用）。surround 云不入主链路。
- Python 工具不依赖 ROS2 环境（除 validate_imu_frame 的 bag 读取）；生成配置中所有路径为绝对路径。
- 根目录不是 git 仓库 → Task 0 初始化；`src/`、`data/`、`outputs/`、`build/`、`install/`、`log/`、`configs/`、`node_modules/` 不入库。
- 所有 commit message 以 `Co-Authored-By: Claude Code <noreply@anthropic.com>` 结尾。
- MINS 为 GPL-3.0、iKalibr 为 BSD-3-Clause：仅内部研发使用，分发前需许可评估（spec §6.3）。

### Calibration Values（后续任务直接引用，不再重复）

- 段数据：`data/hg_data_00047_LAAAVEDJ5S1001711_20261210130456.mcap`，30.0s；消息数：front lidar 300、surround 300、imu 2982、fix 291、每相机 image_compressed 300、camera_info 各 1（latched）、tf_static 1。
- Topics：`/sensing/lidar/front/pointcloud_raw`、`/sensing/lidar/surround/pointcloud`、`/imu/data`、`/fix`、`/sensing/camera/front_wide/{image_compressed,camera_info}`、`/sensing/camera/front_narrow/{image_compressed,camera_info}`。
- AT128 点云字段：x f32@0, y f32@4, z f32@8, intensity f32@12, tag u8@16, line u8@17, **timestamp f64@18**（epoch 秒），point_step 26，47.6% 零填充点。
- IMU：99.4 Hz，rad/s + m/s²，静止段实测 gyro 密度 1.7e-3（保守取最差轴）、accel 0.02 m/s²/√Hz；重力幅值 9.779（取 9.79）；静止段重力倾斜 0.24°；陀螺积分 yaw ≈ 72.08°。
- 内参（与 `calib/calibration/sensing/*.intrinsics.yaml` 逐位一致）：
  - front_wide: fx=1187.2850070342, fy=1187.4189897273, cx=960.8027056646, cy=768.1653833172, D=[9.8535868781, 6.2011860858, -5.87577e-05, 0.0001030396, 0.364361301, 10.2779177124, 10.2991948048, 1.9537906656]，1920×1536
  - front_narrow: fx=1938.406839089, fy=1938.0978546509, cx=966.3532536316, cy=760.6917687202, D=[-3.4231434026, 2.8916667598, 0.0005426094, 4.76842e-05, 0.3801174472, -2.8740752805, 0.9531037853, 2.1838889249]，1920×1536
- 畸变拟合基准（已实测，测试按此断言）：front_narrow brown5 全图 max ≤0.2px；front_wide brown5 中心 80% ROI max ≤0.25px、全图 P95 ≤0.3px；front_narrow radtan4 全图 P95 ≤0.25px；**front_wide radtan4 全图 max ≈10.6px（>5px）不可用**。
- 先验：`T_I_S = T_base_S`（取自 `calib/calibration/sensing/{lidar_front,cam_front_wide,cam_front_narrow}.extrinsics.yaml`，格式 parent_frame: base_link + translation + rotation_quaternion{x,y,z,w}）；lidar_front translation=(1.815003424263, 0.033877418034, 1.284483423976), quat=(0.006142669694940524, 0.038384201456463554, 0.014008926192824577, 0.9991459706541844)。
- MINS 关键配置：cam `do_calib_ext: true, do_calib_int: false, do_calib_dt: false, init_cov_ex_o/ex_p: 1e-6, distortion_model: radtan|equidistant, intrinsics: [fx,fy,cx,cy]`；lidar `max_n: 1, do_calib_ext: true, init_cov_ex_o/ex_p: 1e-6, min_range: 1.5, max_range: 80, raw_do_downsample: true, raw_downsample_size: 2.0, raw_remove_motion_blur: false`；imu `gyro_noise: 1.7e-3, accel_noise: 0.02`（bias 项复制 `src/MINS/mins/config/euroc_mav/config_imu.yaml` 模板值）；`gravity_mag: 9.79, imu_only_init: true`。
- iKalibr 关键配置：LiDAR `Type: PANDAR_XT_POINTS, Weight: 60`；Camera `Type: SENSOR_IMAGE_COMP_GS, Weight: 50, TrackLengthMin: 5, ScaleSplineType: LIN_VEL_SPLINE`；IMU `Type: SENSOR_IMU, AcceWeight: 17.68, GyroWeight: 57.66`（模板值起步，记为可调）；`ReferIMU: /imu/data`；`OptTemporalParams: false, SpatTempPrioriPath: ""`；`KnotTimeDist: {SO3Spline: 0.05, ScaleSpline: 0.05}`；`NDTLiDAROdometer.Resolution: 1.0`；`Preference: {UseCudaInSolving: false, Outputs: [NONE], OutputDataFormat: YAML, ThreadsToUse: -1}`。
- 统一结果 schema（calib yaml 兼容）：`parent_frame: base_link, child_frame: <sensor>, transform{translation, rotation_quaternion{x,y,z,w}}, source: mins|ikalibr, sigma{...}|null, delta_vs_eol_prior{rot_deg, trans_cm}, segment`。

## Review Focus

1. **畸变降阶静默退化**（拟合参数或残差随代码改动变差而无察觉）→ Task 3 测试用实测基准值断言上下界。
2. **PoseJPL 逆约定混淆**（IMU→sensor 与 sensor→IMU 写反，外参符号/转置错误）→ Task 6/8 先验 round-trip 单测：把先验 T 喂给解析器约定，必须原样收回。
3. **rosbag2 单向迭代限制**（SequentialReader 只能前向，二次遍历计数失败）→ Task 5 以"重开 reader 二次遍历"为约定，消息数断言=实际 bag 计数。
4. **MINS 全局 do_calib_ext 误开**（surround 意外进入估计）→ Task 7 配置测试断言 lidar max_n=1 且仅 front topic。
5. **图像时间戳语义漂移**（曝光起始约定未记录，后续换数据时偏差入外参）→ Task 10 配置生成器在输出中写死 `timestamp_convention: exposure_start` 注释，compare 报告引用之。

---

### Task 0: 工作区 git 初始化与测试骨架

**Files:**
- Create: `.gitignore`
- Create: `tests/tools/__init__.py`、`tests/fixtures/`（空目录占位）

**Interfaces:**
- Produces: 根仓库（`main` 分支）；后续所有 Python 任务在根仓库 commit；`src/iKalibr` 的改动在**该仓库自己的** `g150/ros2-humble` 分支 commit。

- [ ] **Step 1: 初始化根仓库**

`cd /workspace/sensing_calibration && git init -b main`

- [ ] **Step 2: 写 `.gitignore`**

内容（每行一项）：`src/`、`data/`、`outputs/`、`configs/`、`build/`、`install/`、`log/`、`node_modules/`、`package-lock.json`、`__pycache__/`、`.pytest_cache/`。保留入库：`tools/`、`tests/`、`docs/`、`calib/`、`reports/`、`package.json`。

- [ ] **Step 3: 安装测试依赖并验证**

Run: `pip3 install --user pytest && python3 -m pytest --version`
Expected: pytest ≥7 输出版本号。

- [ ] **Step 4: 首次提交**

```bash
git add .gitignore tests package.json docs calib
git commit -m "chore: initialize workspace repo with calib params and design docs

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 1: MINS ROS2 构建与冒烟

**Files:**
- 无新建文件（构建产物在 `build/`、`install/`，已 gitignore）

**Interfaces:**
- Produces: `ros2 run mins subscribe` 可用的 mins 包（Task 7 配置的目标、Task 9 运行的主体）。

- [ ] **Step 1: colcon 构建（ROS2 环境）**

```bash
source /opt/ros/humble/setup.bash
cd /workspace/sensing_calibration
colcon build --paths src/MINS/thirdparty/* src/MINS/thirdparty/open_vins/* src/MINS/mins src/MINS/mins_data
```
Expected: 全部包 BUILD SUCCEEDED（16 核约 20–40 分钟；ov_core/ov_eval/mins/mins_data）。
- [ ] **Step 2: 冒烟验证**

Run: `source install/setup.bash && ros2 pkg list | grep -x mins && timeout 5 ros2 run --prefix '' mins subscribe src/MINS/mins/config/euroc_mav/config.yaml 2>&1 | head -5`（或等价方式让 subscribe 以 euroc 配置启动 5 秒不崩溃）。
Expected: mins 包存在；节点打印选项/verbosity 日志后正常退出或超时，无 ABI/链接错误。

### Task 2: iKalibr 依赖安装与第三方构建

**Files:**
- 无仓库文件（系统与 `src/iKalibr/thirdparty/*-install/`）

**Interfaces:**
- Produces: ceres 2.2.0、sophus 1.22.10、magic_enum 0.9.6、pangolin 0.8 装入 /usr/local；iKalibr vendored 第三方（ctraj/opengv/ufomap/veta/tiny-viewer）构建完成——Task 3 移植构建的前置。

- [ ] **Step 1: apt 依赖**

`sudo apt-get install -y libpcl-dev ros-humble-cv-bridge ros-humble-pcl-conversions libyaml-cpp-dev libspdlog-dev libcereal-dev libgoogle-glog-dev libgflags-dev libglew-dev libgl1-mesa-dev libegl1-mesa-dev`
Expected: 全部安装成功（OpenCV 4.5.4、Eigen 3.4 已在机）。

- [ ] **Step 2: 源码装 ceres 2.2.0 与 sophus 1.22.10、magic_enum、pangolin**

ceres: `tar zxvf ceres-2.2.0.tar.gz && cmake -DCMAKE_BUILD_TYPE=Release && make -j16 && sudo make install`；sophus 同法加 `-DSOPHUS_USE_BASIC_LOGGING=ON`；magic_enum v0.9.6（header-only，复制 include）；pangolin v0.8（cmake 默认）。
Expected: `/usr/local/include/ceres/version.h` 显示 2.2；`/usr/local/include/sophus/so3.hpp` 存在。

- [ ] **Step 3: 构建 iKalibr vendored 第三方（ROS 无关）**

Run: `cd src/iKalibr && chmod +x build_thirdparty.sh && ./build_thirdparty.sh`
Expected: `src/iKalibr/thirdparty/*-install/` 各目录生成（此脚本不依赖 ROS，可在移植前跑）。

### Task 3: tools/calib_io.py — 标定文件解析与畸变拟合

**Files:**
- Create: `tools/calib_io.py`
- Create: `tools/__init__.py`（空）
- Test: `tests/tools/test_calib_io.py`

**Interfaces:**
- Produces（后续所有工具 import 自 `calib_io`）:
  - `SE3` dataclass：`translation: np.ndarray(3,)`、`quat_xyzw: np.ndarray(4,)`；方法 `to_matrix4() -> np.ndarray(4,4)`、`inv() -> SE3`
  - `CameraIntrinsics` dataclass：`fx, fy, cx, cy: float`、`d: np.ndarray(8,)`、`width, height: int`、`frame_id: str`
  - `load_extrinsics(calib_dir: Path, frame: str) -> SE3`（读 `calib/calibration/sensing/<frame>.extrinsics.yaml`）
  - `load_intrinsics(calib_dir: Path, frame: str) -> CameraIntrinsics`
  - `fit_distortion(intr: CameraIntrinsics, model: str) -> FitResult`，`model ∈ {"brown5","radtan4","equi4"}`；`FitResult{params: np.ndarray, p95_px: float, max_px: float, roi80_max_px: float}`
  - `fit_all(intr: CameraIntrinsics) -> dict[str, FitResult]` + `write_fit_report(fits, out: Path)`（写 `distortion_fit.json`）

- [ ] **Step 1: 写失败测试**

```python
import numpy as np
from tools.calib_io import load_extrinsics, load_intrinsics, fit_distortion

CALIB = Path("calib/calibration/sensing")

def test_load_extrinsics_front_lidar():
    se3 = load_extrinsics(CALIB, "lidar_front")
    assert np.allclose(se3.translation, [1.815003424263, 0.033877418034, 1.284483423976])
    assert np.allclose(se3.quat_xyzw, [0.006142669694940524, 0.038384201456463554,
                                       0.014008926192824577, 0.9991459706541844])
    T = se3.to_matrix4()
    assert T.shape == (4, 4) and np.allclose(T @ se3.inv().to_matrix4(), np.eye(4))

def test_load_intrinsics_front_wide():
    intr = load_intrinsics(CALIB, "cam_front_wide")
    assert np.isclose(intr.fx, 1187.2850070342) and len(intr.d) == 8

def test_fit_front_narrow_brown5():
    intr = load_intrinsics(CALIB, "cam_front_narrow")
    r = fit_distortion(intr, "brown5")
    assert r.max_px < 0.2          # 实测基准

def test_fit_front_wide_radtan4_unusable():
    r = fit_distortion(load_intrinsics(CALIB, "cam_front_wide"), "radtan4")
    assert r.max_px > 5            # 实测 10.6px → 必须判不可用

def test_fit_front_wide_brown5_central_roi_ok():
    r = fit_distortion(load_intrinsics(CALIB, "cam_front_wide"), "brown5")
    assert r.roi80_max_px < 0.25 and r.p95_px < 0.3
```

- [ ] **Step 2: 跑测试确认失败**

Run: `python3 -m pytest tests/tools/test_calib_io.py -v`
Expected: FAIL（ModuleNotFoundError: tools.calib_io）

- [ ] **Step 3: 实现 `calib_io.py`**

解析用 `yaml.safe_load`；畸变拟合复用已验证算法：全图像素网格采样归一化坐标，`distort_rational`（OpenCV 有理模型：分子 1+k1r²+k2r⁴+k3r⁶ / 分母 1+k4r²+k5r⁴+k6r⁶ + 切向 p1,p2）为目标，`scipy.optimize.least_squares` 拟合各降阶模型（brown5=[k1,k2,p1,p2,k3]，radtan4=[k1,k2,p1,p2]，equi4=[k1,k2,k3,k4] 等距投影模型），像素单位残差统计 p95/max/中心80%ROI max。

- [ ] **Step 4: 跑测试确认通过**

Run: `python3 -m pytest tests/tools/test_calib_io.py -v`
Expected: 全 PASS

- [ ] **Step 5: Commit**

```bash
git add tools/calib_io.py tools/__init__.py tests/tools/test_calib_io.py
git commit -m "feat(tools): calib param parsing and distortion model reduction with pinned residuals

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 4: tools/validate_imu_frame.py — IMU 帧校验

**Files:**
- Create: `tools/validate_imu_frame.py`
- Test: `tests/tools/test_validate_imu_frame.py`

**Interfaces:**
- Consumes: `calib_io`（无 SE3 依赖，独立）。
- Produces: `find_static(acc_mag, gyro_mag, g=9.79) -> tuple[int,int]`（最长满足 |‖a‖−g|<0.1 且 ‖ω‖<0.01 的连续段索引）；`gravity_tilt(acc_mean) -> float`（度）；`integrate_yaw(gyro_z, ts) -> float`；CLI `python3 tools/validate_imu_frame.py <mcap> -o reports/`（bag 读取用 rosbag2_py，需 source ROS2；输出 `<seg>_imu_frame_check.md`）。

- [ ] **Step 1: 写失败测试**（合成数据，不依赖 bag/ROS2）

```python
def test_find_static_detects_static_prefix():
    # 200 帧 g=[0,0,9.79] 静态 + 100 帧含机动
    start, end = find_static(np.full(300, 9.79), gyro_mag)
    assert start == 0 and end >= 199

def test_gravity_tilt_zero_for_upright():
    assert abs(gravity_tilt(np.array([0.0, 0.0, 9.79]))) < 1e-9

def test_integrate_yaw_constant_rate():
    assert np.isclose(integrate_yaw(np.array([0.1]), np.array([0.0, 1.0])), 0.1)
```

- [ ] **Step 2: 跑测试确认失败** — `python3 -m pytest tests/tools/test_validate_imu_frame.py -v` → FAIL

- [ ] **Step 3: 实现核心函数 + rosbag2_py CLI**

bag 读取：`source /opt/ros/humble/setup.bash` 后 `rosbag2_py.SequentialReader().open(path)`，取 `/imu/data`（99.4Hz）与 `/fix`；对 00047 段预期输出：重力倾斜 ≈0.24°（通过线 <1°），yaw 积分 72.08° vs /fix 位移航向 ±5° 粗检（/fix 非 RTK，在报告中明示）。

- [ ] **Step 4: 跑单测通过 + 段集成运行**

Run: `python3 -m pytest tests/tools/test_validate_imu_frame.py -v` → PASS；随后 `python3 tools/validate_imu_frame.py data/hg_data_00047_*.mcap -o reports/`
Expected: 报告显示 tilt<1° PASS、yaw 一致性 ±5° PASS。

- [ ] **Step 5: Commit**

```bash
git add tools/validate_imu_frame.py tests/tools/test_validate_imu_frame.py reports/
git commit -m "feat(tools): IMU frame identity validation (gravity tilt + yaw consistency)

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 5: iKalibr ROS2 移植 — 打包层与分支

**Files（在 `src/iKalibr` 仓库内，分支 `g150/ros2-humble`）:**
- Modify: `package.xml`、`CMakeLists.txt`、`src/calib/calib_data_manager.cpp`（仅 include 与占位，使编译通过）、各 ROS1 专属引用
- Create: `PORTING.md`（移植记录：四层差异清单）

**Interfaces:**
- Produces: `colcon build --packages-select ikalibr` 在 ROS2 Humble 下编译通过（此时读包层可先以编译桩通过，Task 6 完成真实替换）；分支四层 commit 的第 1 层。

- [ ] **Step 1: 建分支**

`cd src/iKalibr && git checkout -b g150/ros2-humble`

- [ ] **Step 2: 打包改造**

package.xml：format 3、`<build_type>ament_cmake</build_type>`、依赖改为 `rclcpp, rosbag2_cpp, rosbag2_storage_mcap, sensor_msgs, cv_bridge(仅解码用可移除), pcl_conversions, ament_cmake`；移除 `velodyne_msgs/velodyne_pointcloud/rosserial`；`msg/LivoxCustomMsg.msg` 移入新建本地接口包 `ikalibr_msgs`（同仓库子目录或并列包）。CMakeLists：catkin → ament_cmake；VLP_16_PACKET/event 等 ROS1 专属路径用 `#ifdef IKALIBR_ROS2` 编译排除（保留代码）。
注意：`rosbag::Bag` 涉及面为 `src/calib/calib_data_manager.cpp` + `exe/tool/*.cpp`（工具集）。工具集（bag_merge 等）一并编译排除（`IKALIBR_ENABLE_TOOLS` 默认 OFF），只保 `ikalibr_prog` 目标。

- [ ] **Step 3: 构建验证**

Run: `source /opt/ros/humble/setup.bash && cd /workspace/sensing_calibration && colcon build --packages-select ikalibr_msgs ikalibr`
Expected: BUILD SUCCEEDED（读包层若未完成可用最小桩：保留 rosbag1 头但此层不动编译会失败——**正确做法**是本任务同步完成 Task 6 Step 1-2 的替换骨架，即 calib_data_manager 改为调用 `rosbag2_cpp::Reader` 的编译态占位，行为在 Task 6 补齐）。

- [ ] **Step 4: Commit（第 1 层：打包）**

```bash
cd src/iKalibr
git add -A && git commit -m "port(ros2): ament packaging layer, guard ROS1-only paths, ikalibr_msgs interface package

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 6: iKalibr ROS2 移植 — 读包层（rosbag2 直读 mcap）

**Files（`src/iKalibr`，分支同上）:**
- Modify: `src/calib/calib_data_manager.cpp`、`include/calib/calib_data_manager.h`

**Interfaces:**
- Consumes: Task 5 的 ament 骨架。
- Produces: `CalibDataManager` 公共 API 不变；内部 bag 迭代经 `rosbag2_cpp::Reader`（`rosbag2_storage_mcap` 插件自动按扩展名识别 .mcap）。关键约定：**SequentialReader 单向前向**——原 rosbag::View 的"先计数后迭代"两遍逻辑改为**每遍重新 open()**；topic/时间窗过滤在迭代中手工完成（`view.addQuery(TopicQuery, beg, end)` 等价语义）。

- [ ] **Step 1: 替换读包实现**

`rosbag2_cpp::Reader` + `reader.open(storage_options{"", "mcap"}, converter_options{"", ""})`；消息经 `rclcpp::Serialization<sensor_msgs::msg::X>` 反序列化为 ROS2 类型。`MessageNumInTopic` 用重开 reader 计数实现。
- [ ] **Step 2: 计数验证（替代单测）**

写 5 行临时代码或日志断言：对段 00047 打开读包层，逐 topic 计数 == Global Constraints 的消息数表（front 300 / imu 2982 / 每相机 300 / camera_info 1）。Expected: 完全一致；不一致则过滤逻辑有错。
- [ ] **Step 3: Commit（第 2 层：读包）**

```bash
git add -A && git commit -m "port(ros2): replace rosbag1 View with rosbag2_cpp Reader, reopen-for-count semantics

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 7: iKalibr ROS2 移植 — 消息层与入口

**Files（`src/iKalibr`，分支同上）:**
- Modify: `src/sensor/{imu,camera,lidar,depth,radar}_data_loader.cpp`、`include/sensor/*_data_loader.h`、`src/sensor/sensor_model.cpp`、`exe/solver/main.cpp`

**Interfaces:**
- Consumes: Task 6 读包层产出的 ROS2 消息类型。
- Produces: 全部加载器消费 ROS2 类型：`sensor_msgs::msg::Imu::SharedPtr`、`CompressedImage::SharedPtr`、`PointCloud2::SharedPtr`；`MsgType::ConstPtr → typename MsgType::SharedPtr`（模板 CheckMessage 同步改）；PANDAR_XT_POINTS 路径 `pcl::fromROSMsg` 换 `pcl_conversions`（ROS2 PointCloud2 字段布局兼容，timestamp f64@18 直读）；压缩图像解码**不用 cv_bridge**，用 `cv::imdecode(msg->data, cv::IMREAD_COLOR)` + 按下游期望转 mono8（对照原 ROS1 路径确认色彩约定）；main：`ros::init/NodeHandle` → `rclcpp::init` + node `ikalibr_prog` `declare_parameter("config_path")`，读参后进入原求解流程，退出前 `rclcpp::shutdown()`。

- [ ] **Step 1: 逐加载器替换**（imu → camera → lidar 顺序，每改一个编译一次）
- [ ] **Step 2: main.cpp 替换**，`colcon build --packages-select ikalibr` BUILD SUCCEEDED
- [ ] **Step 3: 最小冒烟（手写配置）**

复制 `src/iKalibr/config/ikalibr-config.yaml` 为 `configs/00047/ikalibr/ikalibr-config.yaml`，按 Global Constraints 的 iCal Values 填入（BagPath 指向 .mcap 绝对路径、SENSOR_IMU + PANDAR_XT_POINTS + 2×SENSOR_IMAGE_COMP_GS、内参 cereal 文件手写两份）。运行 `source install/setup.bash && ros2 run ikalibr ikalibr_prog --ros-args -p config_path:=configs/00047/ikalibr/ikalibr-config.yaml`。
Expected: 读包计数正确打印 → 前端跟踪/NDT 初始化 → 求解完成 → `outputs/00047/ikalibr/ikalibr_param.yaml` 生成（pangolin 窗口可 Ctrl-C；结果在窗口阻塞前已写盘）。若 NDT 初始化失败：Resolution 0.5 + BeginTime 裁到动态段（18s 起）。
- [ ] **Step 4: Commit（第 3/4 层合并提交，注明）**

```bash
git add -A && git commit -m "port(ros2): ROS2 message loaders (imu/camera/lidar), rclcpp entry, smoke-tested on segment 00047

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```
（另在根仓库 `git add PORTING.md 路径链接` 或直接在 src/iKalibr 内维护 PORTING.md）

### Task 8: tools/gen_ikalibr_config.py — iKalibr 配置生成器

**Files:**
- Create: `tools/gen_ikalibr_config.py`
- Test: `tests/tools/test_gen_ikalibr_config.py`

**Interfaces:**
- Consumes: `calib_io.{load_extrinsics, load_intrinsics, fit_all, SE3}`；Task 7 冒烟的手写配置（作为 golden 对照）。
- Produces: `generate(mcap: Path, calib_dir: Path, out_dir: Path) -> dict[str, Path]`，写 `configs/<seg>/ikalibr/ikalibr-config.yaml` + `cam_front_{wide,narrow}-intri.yaml`（cereal pinhole_brown_t2/pinhole_fisheye 按拟合选型）+ 选型残差并入 `distortion_fit.json`。含 `timestamp_convention: exposure_start` 注释行。

- [ ] **Step 1: 写失败测试**：对段 00047 调 generate，断言 yaml 可解析、BagPath 为绝对 .mcap 路径、LiDAR Type==PANDAR_XT_POINTS、Camera 2 台且 Type==SENSOR_IMAGE_COMP_GS、OptTemporalParams==false、SpatTempPrioriPath 为空、配置含注释 `timestamp_convention: exposure_start`、cereal 文件含 `polymorphic_name: pinhole_` 且 focal_length==1187.2850070342（front_wide）。
- [ ] **Step 2: 跑测试确认失败** → FAIL
- [ ] **Step 3: 实现**：模板替换（从 Task 7 手写配置出发参数化）；畸变选型规则=同模型族优先（双算法一致），front_wide 若 equi4 P95<0.3px 选 equi4（MINS+iKalibr 同族）否则 brown5；先验全自由（空先验文件）。
- [ ] **Step 4: 跑测试通过 + 与手写配置 diff 复核**（路径外的键值应一致）→ PASS
- [ ] **Step 5: 畸变选型用户签核**：把 `distortion_fit.json`（各模型残差表 + 选型结论）呈交用户签核后，方可用于 Task 13 的全量运行（spec 决策要求首跑前签核）。
- [ ] **Step 6: Commit**

```bash
git add tools/gen_ikalibr_config.py tests/tools/test_gen_ikalibr_config.py
git commit -m "feat(tools): iKalibr config generator with distortion model selection

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 9: tools/gen_mins_config.py — MINS 配置生成器

**Files:**
- Create: `tools/gen_mins_config.py`
- Test: `tests/tools/test_gen_mins_config.py`

**Interfaces:**
- Consumes: `calib_io`；MINS 配置键名（Global Constraints）。
- Produces: `generate(mcap: Path, calib_dir: Path, out_dir: Path) -> dict[str, Path]`，写 `configs/<seg>/mins/` 下 OpenCV FileStorage 组（`config.yaml` 主文件 + `config_{system,imu,camera,lidar,estimator,init}.yaml` 子文件，首行 `%YAML:1.0`）。subscribe 模式（无 path_bag 概念）。

- [ ] **Step 1: 写失败测试**：生成后逐文件 strip 首行 `yaml.safe_load`；断言 `lidar.max_n==1`、`lidar.do_calib_ext==true`、`lidar0.topic==/sensing/lidar/front/pointcloud_raw`、`cam.max_n==2`、两相机 `do_calib_ext==true && do_calib_dt==false && do_calib_int==false`、`T_imu_lidar` 与先验 round-trip 一致（矩阵→4×4→与 calib yaml T 逐元素 1e-9）、`gyro_noise==1.7e-3`、`accel_noise==0.02`、`gravity_mag==9.79`；断言无 gps 键、无 surround topic 字符串。
- [ ] **Step 2: 跑测试确认失败** → FAIL
- [ ] **Step 3: 实现**：`cv2.FileStorage`（本机 OpenCV 4.5.4 python 可用）或手写缩进格式；`T_imu_cam/T_imu_lidar` 从 extrinsics yaml 直接取（identity IMU）。
- [ ] **Step 4: 跑测试通过** → PASS
- [ ] **Step 5: Commit**

```bash
git add tools/gen_mins_config.py tests/tools/test_gen_mins_config.py
git commit -m "feat(tools): MINS ROS2 subscribe-mode config generator

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 10: MINS 链路运行（段 00047）

**Files:**
- 产物：`outputs/00047/mins/`（gitignore 内）

**Interfaces:**
- Consumes: Task 1 构建、Task 9 配置。
- Produces: `outputs/00047/mins/{lidar0,cam0,cam1}_ext_{est,std}.txt` + 轨迹文件（Task 11 解析对象）。

- [ ] **Step 1: 静止段冒烟**：`ros2 bag play data/hg_data_00047_*.mcap --duration 15` 配 `ros2 run mins subscribe configs/00047/mins/config.yaml`，确认三传感器测量日志流式出现、无 chi2 风暴、外参不瞬间偏离先验。
- [ ] **Step 2: 全段运行**：完整 30s 回放（play 不加 duration）。若外参序列立刻发散：依次检查畸变拟合选型（front_wide 换 equi4/use_mask）、IMU 噪声初值（放大 10×重试）。
- [ ] **Step 3: 结果初检**：`lidar0/cam0/cam1` 三个 `*_ext_est.txt` 均有完整时序；末 5s 外参变化斜率小（不硬性收敛——30s 激励弱为已知风险，记录斜率入报告）。

### Task 11: tools/parse_results.py — 结果统一

**Files:**
- Create: `tools/parse_results.py`
- Test: `tests/tools/test_parse_results.py`、fixtures `tests/fixtures/{mins_ext_est.txt,ikalibr_param.yaml}`

**Interfaces:**
- Consumes: MINS `*_ext_est.txt`（列：time qx qy qz qw px py pz + 7 列 σ）；iKalibr `ikalibr_param.yaml`（EXTRI: SO3_*/POS_* 按 topic 键）。
- Produces: `parse_mins_ext(path: Path) -> MinsExtSeries{times, quats_xyzw, trans, sigmas}`；`parse_ikalibr(path: Path) -> dict[str, SE3]`；`unify(seg: str, source: str, ...) -> dict` 并写 `outputs/<seg>/results_<source>.yaml`（统一 schema 见 Global Constraints）。
- **约定校验**：MINS PoseJPL 状态与配置 T_imu_sensor 的方向关系（JPL 存逆），实现时以"先验 round-trip"定夺：把已知 T 按选定解释变换后必须还原为先验本身，该测试作为解析器的一部分。

- [ ] **Step 1: 写失败测试**：fixtures 手造（MINS 文本 3 行已知值；iKalibr yaml 按 Task 7 冒烟实际输出格式复制最小片段——**以真实输出为准**，第一次冒烟后固化）；断言解析回 SE3 数值正确、round-trip 测试通过、unify 输出 schema 键齐全（parent_frame/child_frame/source/sigma/delta_vs_eol_prior/segment）。
- [ ] **Step 2: 确认失败** → FAIL
- [ ] **Step 3: 实现**（iKalibr cereal yaml 的精确布局以 Task 7 输出为准；四元数分量顺序 wxyz/xyzw 以 round-trip 对先验定夺并注释）。
- [ ] **Step 4: 单测通过 + 对真实输出运行**：`python3 tools/parse_results.py --seg 00047 --tool mins` 与 `--tool ikalibr`，各生成 results_*.yaml，人工抽查 delta_vs_eol_prior 合理（度/厘米级）。
- [ ] **Step 5: Commit**

```bash
git add tools/parse_results.py tests/tools/test_parse_results.py tests/fixtures/
git commit -m "feat(tools): unified result parsing for MINS/iKalibr with prior round-trip convention test

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 12: tools/compare_results.py — 对比报告

**Files:**
- Create: `tools/compare_results.py`
- Test: `tests/tools/test_compare_results.py`

**Interfaces:**
- Consumes: `results_{mins,ikalibr}.yaml`（Task 11）、`distortion_fit.json`、IMU 校验报告。
- Produces: `build_report(result_files: list[Path], out: Path) -> str`（markdown 表：3 外参 × {EOL 先验, MINS, iKalibr} × Δrot(°)/Δtrans(cm)/MINS σ/交叉差/末窗稳定性；verdict 列只报数字 + CAUTION 建议线 交叉差>1°/5cm；嵌入畸变残差与 `timestamp_convention: exposure_start` 声明）。

- [ ] **Step 1: 写失败测试**：手造两份 results yaml（已知差值），断言表格行含 Δrot/Δtrans 精确数值、CAUTION 在交叉差>1° 时出现、<阈值时 PASS 数字列。
- [ ] **Step 2: 确认失败** → FAIL
- [ ] **Step 3: 实现**（纯函数 + markdown 输出；多段聚合 `--ab` 奇偶划分留接口，段不足时跳过）。
- [ ] **Step 4: 单测通过 + 生成真实报告** `reports/00047_v1_poc.md` → 人工读数
- [ ] **Step 5: Commit**

```bash
git add tools/compare_results.py tests/tools/test_compare_results.py reports/
git commit -m "feat(tools): cross-algorithm comparison report

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

### Task 13: tools/run_segment.sh 与端到端验证

**Files:**
- Create: `tools/run_segment.sh`

**Interfaces:**
- Consumes: Task 4/8/9/10/11/12 全部工具。
- Produces: 一条命令 `tools/run_segment.sh data/<seg>.mcap` 完成：IMU 校验 → 双配置生成 → `ros2 bag play` + MINS subscribe（后台并行）→ iKalibr 运行 → 双结果解析 → 对比报告。

- [ ] **Step 1: 实现脚本**（`set -euo pipefail`；段名从文件名正则 `hg_data_(\d+)_` 提取；MINS play 与 subscribe 进程管理：先起 subscribe 再 play，play 结束后优雅停 subscribe）。
- [ ] **Step 2: 端到端重跑段 00047**，比对 `reports/00047_v1_poc.md` 与 Task 10-12 手工链路结果一致（同配置同数据 → 双算法结果可复现）。
- [ ] **Step 3: 验收自查**（对照 spec §六）：双链路完整产出 3 目标外参+不确定性 ✅；围绕先验无无依据跳变 ✅；交叉差与不可解释项列入报告 ✅；MINS σ/Hessian 弱方向记录 ✅。
- [ ] **Step 4: Commit**

```bash
git add tools/run_segment.sh
git commit -m "feat(tools): one-command segment driver, E2E verified on 00047

Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

## Parallelization / 时序

```
Task 0 → {Task 1, Task 2} 并行 → Task 5 → Task 6 → Task 7（移植关键路径）
       ↘ Task 3 → Task 4 → Task 8 → Task 9 → Task 10（与移植并行）
Task 7 完成后 → Task 8 可比对 golden；Task 11 → 12 → 13 收尾
```
首段关键路径 = 移植（Task 5-7，3–5 天）；全部完成后每新增一段 ≈ 30 分钟（Task 13 脚本）。
