# G150 售后在线标定 · 离线回放 PoC

G150 售后场景中，雷达/相机维修拆装或支架受力后外参发生变化，需要**无靶标、快速**恢复外参。
本仓库是该主线的第一步 PoC：在已录制的 **MCAP 数据**上离线回放，跑通
**MINS 在线运动估计 + iKalibr 批量精化** 双链路，验证数据条件、先验机制与结果一致性，
为后续车端流式在线版本与全车分组扩展打基础。**ROS2 Humble 全原生**。

**目标外参（3 个，均相对 `base_link`；参考 IMU ≈ base_link，恒等假设已经 IMU 帧校验确认）**：

- `lidar_front`（AT128 前向主雷达）
- `cam_front_wide`（前向广角相机，equi4 畸变模型）
- `cam_front_narrow`（前向窄角相机，brown5 畸变模型）

## 结果概览（段 00047）

| 外参 | MINS Δrot (°) | MINS Δtrans (cm) | 末 5s 斜率 |
|---|---|---|---|
| lidar_front | 0.010 | 0.038 | 0.003°/s / 0.008 cm/s |
| cam_front_wide | 0.177 | 0.682 | 0.037°/s / 0.140 cm/s |
| cam_front_narrow | 0.204 | 0.769 | 0.039°/s / 0.149 cm/s |

全部围绕 EOL 先验、无无依据跳变；iKalibr 本段 N/A（激励不足，见[已知限制](#已知限制)）。

## 目录结构

```
sensing_calibration/
├── data/                     # 录制的 MCAP bag（~GB/段，gitignore）
│   └── hg_data_<段号>_....mcap
├── calib/                    # 下线 EOL 标定 yaml（先验来源）
├── configs/<段号>/           # 生成的双工具配置（mins/ + ikalibr/）
├── outputs/<段号>/            # 运行产物（gitignore）：ext 序列、求解日志、results_*.yaml
├── reports/                  # 对比报告、IMU 校验报告
├── tools/                    # 全部 Python 工具 + 一键驱动脚本
├── tests/                    # pytest 测试（48 项）
├── docs/                     # 方案文档、spec、plan
└── src/                      # vendored 上游源码
    ├── MINS/                 # MINS（上游原样，零改动）
    └── iKalibr/              # iKalibr（含 ROS2 Humble 移植，见 src/iKalibr/PORTING.md）
```

`src/` 为 vendored 上游开源仓库：MINS 原样使用；iKalibr 含 ROS2 移植层
（catkin→ament、rosbag1→rosbag2_cpp、rclcpp 入口），移植范围与逐层验证记录见
`src/iKalibr/PORTING.md`。

## 环境依赖

- Ubuntu 22.04 + **ROS2 Humble**（含 `ros-humble-rosbag2-storage-mcap`）
- `xvfb`（iKalibr 的 Pangolin 窗口在 headless 下需要）
- Python 3：`numpy`、`pyyaml`、`opencv-python`（FileStorage 读 MINS 配置 / imdecode 解码压缩图像）；`scipy`（仅测试用）
- iKalibr 第三方依赖：`src/iKalibr/build_thirdparty.sh` 构建
  ceres/sophus/magic_enum/pangolin + vendored ctraj/tiny-viewer/opengv/ufomap/veta
  （veta 真源恢复自镜像仓库、含本地 `veta::` namespace 导出补丁，细节见 PORTING.md）

## 构建

> **⚠️ 关键陷阱：colcon 必须从本仓库根目录（`/workspace/sensing_calibration`）执行。**
> 在 `src/iKalibr` 下执行会把 build/install/log 污染进该目录。

```bash
cd /workspace/sensing_calibration
colcon build            # MINS 4 包 + iKalibr 8 库 + ikalibr_prog + ikalibr_msgs
```

之后 source 环境（colcon 的 setup.bash 引用未定义变量，脚本内需 `set +u` 包裹）：

```bash
set +u; source install/setup.bash; set -u
```

## 一键运行

```bash
tools/run_segment.sh data/hg_data_<段号>_....mcap
```

一条命令完成 7 个阶段：

1. IMU 帧校验（重力倾角 + 陀螺积分 vs /fix 位移航向交叉校验） → `reports/<段号>_imu_frame_check.md`
2. 双工具配置生成（MINS OpenCV FileStorage 组 + iKalibr yaml）
3. MINS subscribe + bag play 并行（/tf 与 /mins 话题同步录制）
4. 从 /tf 录制提取 MINS 外参时序（3 个 `*_ext_est.txt`）
5. iKalibr 求解（`xvfb-run` headless，超时可经 `IK_TIMEOUT` 秒数覆盖，默认 3600）
6. 双结果统一解析 → `outputs/<段号>/results_{mins,ikalibr}.yaml`
7. 对比报告 → `reports/<段号>_v1_poc.md`

段号从文件名 `hg_data_(\d+)_` 提取；数据放入 `data/` 即可。环境就绪后每新增一段约 30 分钟。

> iKalibr 未能产出 `ikalibr_param.yaml` **不算脚本失败**（弱激励段的已知行为，见下），
> 报告中该列渲染为 N/A；MINS 失败则是致命错误。

## 工具清单

| 工具 | 职责 | 调用 |
|---|---|---|
| `tools/calib_io.py` | EOL 标定 yaml 解析、畸变模型拟合与选型 | 被其他工具 import |
| `tools/validate_imu_frame.py` | IMU 帧一致性校验（重力倾角 <1°、陀螺/位移航向差 ≤5°） | `python3 tools/validate_imu_frame.py <bag> -o reports/` |
| `tools/gen_mins_config.py` | MINS subscribe 模式配置生成器 | 被 run_segment 调用 |
| `tools/gen_ikalibr_config.py` | iKalibr 配置生成器（含畸变选型） | 被 run_segment 调用 |
| `tools/capture_mins_ext.py` | /tf 录制 → MINS 外参时序文本 | 被 run_segment 调用 |
| `tools/parse_results.py` | 双工具输出 → 统一 schema yaml | `python3 tools/parse_results.py --seg <段号> --tool mins\|ikalibr` |
| `tools/compare_results.py` | 对比报告渲染（表格/交叉差/稳定性/声明区） | `python3 tools/compare_results.py --seg <段号>` |
| `tools/run_segment.sh` | 上述全部的一键驱动 | `tools/run_segment.sh <bag路径>` |

## 结果解读

**统一 schema**（`outputs/<段号>/results_*.yaml`）：每条记录含
`parent_frame`（base_link）、`child_frame`、`transform`（translation + rotation_quaternion xyzw）、
`source`（mins/ikalibr）、`sigma`、`delta_vs_eol_prior`（rot_deg/trans_cm）、`segment`。

**方向约定**（round-trip 测试钉死，勿臆断取逆）：估计值 = `T_base_link_sensor`，
与 EOL 先验同方向；iKalibr `SO3_CmToBr`/`POS_CmInBr`（"Cm in Br"）同理。

**报告列**：

- Δrot/Δtrans —— 估计与 EOL 先验的相对旋转角（`arccos((tr-1)/2)`，度）与平移差（cm）
- 交叉差 —— 两工具最终估计之间的差；**超过 1° / 5 cm 触发 CAUTION 建议**（verdict 列只报数字）
- MINS σ —— `null` 表示 **subscribe 模式无协方差输出（无数据）**，不是"零不确定度"
- 末 5s 斜率 —— MINS 在线序列末 5 秒最小二乘斜率（收敛稳定性观察）
- 声明区 —— 时间戳约定（exposure_start）、畸变残差表、IMU 校验 Verdict、iKalibr N/A 原因

## 已知限制

1. **iKalibr 本段（00047）N/A——数据激励不足，非移植缺陷。**其旋转初始化激励门
   要求 `cov(2) > 0.25`，本段平滑激励实测 0.029（差 ~9×）。求解器经逐层验证
   （读包/跟踪/IMU 样条收敛），且**位级确定**——同一数据每次重跑停在同一门。
   获取双源交叉验证需"静→动"跳变式激励更充分的采集段。不修改上游门限（移植范围外）。
2. **MINS subscribe 是在线估计器**：run-to-run 末值波动 ~0.15°/0.6cm 属固有行为
   （wall-clock 消息到达时序），以末窗斜率观察收敛性。
3. **MINS σ 无输出**：subscribe 模式 /tf 采集不含协方差；σ 分析需离线 dump 模式（后续扩展）。
4. **非目标（本 PoC 不做）**：Mid360 单机重标定、8 相机全量标定、时间偏移估计、
   车端流式在线节点（见 spec §二）。

## 测试

```bash
python3 -m pytest tests/ -q    # 48 项，约 5 分钟
```

覆盖：畸变模型数学、IMU 校验、双配置生成、解析方向约定（先验 round-trip）、
报告渲染与 CAUTION 阈值。

## 文档与许可

- 设计文档（spec）：`docs/superpowers/specs/2026-12-10-g150-offline-calibration-poc-design.md`
- 执行计划（plan）：`docs/superpowers/plans/2026-12-11-g150-offline-calibration-poc-ros2.md`
- 上游方案文档：`docs/g150_aftermarket_online_calibration_plan.md`
- iKalibr ROS2 移植说明：`src/iKalibr/PORTING.md`

`src/MINS`、`src/iKalibr` 为上游开源代码（GPL/BSD 许可），仅供内部使用；
MINS 零改动，iKalibr 改动均在 `IKALIBR_ROS2` 守卫内（ROS1 构建不受影响）。
