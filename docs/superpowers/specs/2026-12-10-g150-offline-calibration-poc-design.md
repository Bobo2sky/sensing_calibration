# G150 售后在线标定 · 离线回放 PoC 设计文档

> **文档状态**：待评审
> **日期**：2026-12-10
> **依据**：`docs/g150_aftermarket_online_calibration_plan.md`（评审稿 V2.3）+ 需求对齐结论
> **关联计划文件**：会话计划文档（含三路代码勘察完整结论）

---

## 一、意图与背景

G150 售后场景中，雷达/相机维修拆装或支架受力后外参发生变化，需要**无靶标、快速**恢复外参。
方案文档主线为 MINS 在线运动标定 + iKalibr 批量精化复核的双算法路线。

本 PoC 是该主线的第一步：**在已录制的 MCAP 数据上离线回放，跑通 MINS 与 iKalibr 双链路**，
验证数据条件、先验机制与结果一致性，为后续车端流式在线版本与全车分组扩展打基础。

### 与方案文档的必要偏差（由数据现实决定）

| 方案文档假设 | 数据现实 | 本 PoC 处理 |
|---|---|---|
| Fairy 顶部雷达作多雷达中心参考节点 | bag 中无 Fairy topic | 参考节点改为 AT128 + 融合 surround 云 |
| 可对"变化的某台 Mid360"单独重标定 | bag 中无 4 路 Mid360 原始点云，仅有车端融合后的 surround 云（base_link 系、逐点时间丢失，且其融合已使用当前外参） | Mid360 单机重标定本 PoC **不做**；surround 云仅作固定参考地图/旁证 |
| 下线外参含 T_base_imu | `/tf_static` 与 calib 目录均无 IMU 安装外参；用户确认 `/imu/data` 发布数据**已做杆臂调整** | 按参考 IMU 系 ≈ base_link 处理，含假设校验步骤（见 §五.6） |

## 二、目标 / 非目标 / 反目标

**目标**
1. 建立一条从 MCAP bag 到 MINS/iKalibr 可运行输入的**数据准备管线**（mcap → rosbag1，仅保留必要 topic）。
2. 建立**先验/配置生成器**：从 calib yaml + /tf_static + camera_info 生成两种算法的全部配置文件。
3. 跑通 **MINS 链路**：以参考 IMU 为中心，在线估计 AT128 + front_wide + front_narrow 的外参（其余固定）。
4. 跑通 **iKalibr 链路**：同一数据连续时间批量精化 + 复核，硬固定非目标外参。
5. 建立**结果统一与对比工具**：两算法结果回写到与 calib yaml 相同的 schema，产出对比报告。
6. 输出 T_base_imu≈identity 假设的**校验结论**。

**非目标（本 PoC 不做）**
- 车端流式在线节点开发与实时性优化
- Mid360 单机外参标定、Fairy 适配
- 8 相机全量标定（本 PoC 只做前向 2 相机；其余相机为后续横向复制）
- 时间偏移估计（V1 固定）、滚动快门参数估计（视相机实际型号确认）
- 自动写车与回滚机制

**反目标（即使技术上跑通也算失败）**
- 无依据的外参跳变被当作"标定成功"输出
- MINS 与 iKalibr 结果不一致时取平均、掩盖分歧
- 弱可观方向被强行输出为高置信结果
- IMU 系≈base_link 假设未经验证就作为结论基础

## 三、约束

- 数据：当前 1 段 30s bag（hg_data_00047），用户确认多段会补回；A/B 留出验证依赖补回数据
- 算法框架为上游干净克隆（无本地修改），适配层必须与源码库解耦（工具目录外置，不改 src/）
**已核实的好消息**：MINS ROS-free 路径真实可用（`run_bag_cli.cpp` 原生读 rosbag1）；MINS 的 PointCloud2 解析只要求 x/y/z 字段（AT128 原始云无需逐点时间即可用）；iKalibr 原生吃 CompressedImage；bag 内容与设计假设完全一致（各 topic 均在、30.0 s）。

**评审发现的关键冲突（已核实解决）**：评审 agent 曾报 bag 内 `camera_info` 为 `plumb_bob`——经逐条解码 bag 消息核实为**误读**：`camera_info` 实际为 `rational_polynomial` 8 系数，且 K/D 与 calib yaml **逐位一致**（front_wide/front_narrow 均验证）。权威模型即 rational_polynomial 8 系数，两来源无冲突。

**8→≤5 系数映射的实测定夺（数值实验）**：
- iKalibr（pinhole_brown_t2 5 系数）：front_narrow 全图 max 0.16px；front_wide 中心 80% ROI max 0.205px、全图 P95 0.224px（仅极角落 max 1.85px）→ **两相机均可用拟合近似**，front_wide 特征提取避开极角落；
- MINS（radtan 仅 4 系数）：front_narrow max 1.60px / P95 0.20px → 可用；front_wide **max 10.6px / rms 1.19px → 不可用**。
- **决策**：配置生成器对每台相机×每种候选降阶模型（radtan4=MINS、equidistant4=MINS/iKalibr fisheye、brown5=iKalibr）做**数值拟合而非截断**，输出 `distortion_fit.json`（各候选的 P95 像素残差），按"双算法同模型族优先、残差最小"选型，首次全量运行前经用户签核。已实测：front_narrow 用 radtan4/brown5 均可；front_wide radtan4 不可用（10.6px）——**首选 equidistant4 候选**（100° FOV 大概率适配，实现时验证）；若所有候选均 >0.5px P95，front_wide 在对应工具链路走**预去畸变**（pinhole 虚拟相机 + MONO8，投影中心不变外参几何不变），畸变系数置零。
- 未用原始 8 系数模型的残余误差计入 C2L 精度预算，是"2px P95"目标的组成部分。
- MINS：ROS2 Humble 原生（colcon 构建，`subscribe` 节点消费 ROS2 topics）；只解析 PointCloud2 的 x/y/z、无逐点时间解析、无内置收敛冻结；`lidar.do_calib_ext` 为**全局开关**（所有 lidar 一起估，无单台覆盖）；运动去畸变为基于索引的均匀时间模型（AT128 点云剔除零点后与真实逐点时间最大偏差 9.7ms → V1 关闭运动模糊去除）
- iKalibr：上游仅 ROS1（本机克隆的 master 分支，远端无 rosfree/ROS2 分支）→ **在 `g150/ros2-humble` 分支移植**；移植面已实测收窄：读包集中在 `calib_data_manager.cpp`（rosbag::Bag/View → rosbag2_cpp::Reader + mcap 插件），消息转换集中在 5 个模板化加载器（ROS1 MsgType::ConstPtr → ROS2 SharedPtr）+ `main.cpp`（ros::init → rclcpp）；V1 裁掉 ROS1 专属依赖（velodyne_*）。**AT128 走 PANDAR_XT_POINTS 开箱可用**：点云 `timestamp` 为 f64@18、epoch 秒、与加载器约定完全一致，加载器只用 x/y/z/timestamp，`ring` 全零仅产生警告，零填充点被 depth<1 过滤。**surround 云逐点时间为 epoch 纳秒，iKalibr 侧彻底排除**。视觉链路可走 `ScaleSplineType: LIN_VEL_SPLINE`（光流三重跟踪，免 COLMAP SfM 估计外参）
- 平台（本机实测）：ROS2 Humble 在机（含 rosbag2_py + rosbag2-storage-mcap，实测可直读本 MCAP）；16 核 / 30GB RAM / 250GB 空闲；iKalibr 移植后本机构建（ceres/sophus/pangolin/pcl 等依赖本机安装），MINS 走 ROS2 colcon 构建
- 数据质量（实测）：`/fix` 为 status=0 普通单点定位（~13m σ），**非 RTK** → 航向校验只能做 ±5° 粗检；IMU 协方差全零（噪声须手填）；静止段实测 gyro 密度 ~4e-4/1.7e-3 rad/s/√Hz、accel ~0.009–0.019 m/s²/√Hz；**静止段重力倾斜 0.24°**（与"已重表达至 base_link"的用户陈述吻合）；bag 00047 运动画像：0–18s 静止 + 末 10s 约 27m 平移 + 72° yaw（激励边缘性充分，30s 偏短为已知风险）

## 四、方案选型（Approaches）

已与用户对齐选定：

1. **交付形态**：离线回放 PoC 优先（非流式在线、非两者并行）——风险最低，方案文档 W1-W2 排期亦以此为前提。
2. **首版范围**：AT128→参考IMU + 前向两相机→参考IMU 最小子图（非 8 相机全量、非仅 AT128）——覆盖 L2L 与 C2L 两条主线，工程量可控。
3. **估计状态**：仅开放 3 个目标外参的 6DoF 增量；内参、时间偏移、其余传感器外参全部固定（与方案文档 2.4 推荐启用顺序一致）。
4. **参考 IMU 处理**：杆臂已调整 → IMU 系视为 base_link，tf_static 外参直接作先验（含校验步骤兜底）。
5. **surround 云的角色**：MINS 中作为**固定参考雷达**（T_imu_surround≈identity）参与建图约束以增强可观性（是否启用以实测为准，可作为配置开关）；iKalibr 中不参与（无逐点时间不可加载）。
6. **全链路 ROS2 Humble 原生（用户决策，2026-12-11）**：废弃 mcap→rosbag1 转换与 iKalibr Docker(ROS1) 路线。MINS 以 ROS2 Humble colcon 构建，经 `subscribe` 节点 + `ros2 bag play` 直播 MCAP（本机已装 rosbag2-storage-mcap，数据零转换）；iKalibr 移植到 ROS2 Humble（分支 `g150/ros2-humble`），以 `rosbag2_cpp::Reader` + mcap 存储插件直读 MCAP。理由：车端栈即 ROS2（ipc_msgs 等），后续车端在线阶段无需二次架构转换；数据从 bag 到算法全程 ROS2 消息格式。

## 五、架构设计

```text
                    data/*.mcap (多段, A/B 留出, ROS2 rosbag2 格式)
                          │ 零转换，零拷贝
          ┌───────────────┴────────────────┐
          │                                │
   ros2 bag play (mcap 插件)         iKalibr (ROS2 移植版)
          │ rosbag2_cpp::Reader + mcap 插件直读
   MINS subscribe 节点                        │
   (ROS2 Humble, colcon)             连续时间批量精化
          │                        │
          在线滤波估计               3 目标外参 + Hessian
          3 目标外参 + 协方差          │
          │                        │
          └───────────┬────────────┘
                      ▼
        tools/ 先验/配置生成器 (calib yaml + tf_static + camera_info)
        → configs/MINS/* (OpenCV FileStorage) + configs/iKalibr/* (yaml+cereal)
        → tools/imu_frame_check.py (T_base_imu≈I 校验)
        → tools/ 结果统一与对比
        → 回写 calib yaml schema 候选文件
        → vs 下线外参 / MINS vs iKalibr / 多段稳定性
        → reports/ 对比报告 (markdown)
```

**关键设计决策**：

1. **上游 master 保持干净**：MINS 以 ROS2 overlay 构建（零源码改动）；iKalibr 移植在 `g150/ros2-humble` 分支进行，移植补丁保持结构化（读包层/消息层/打包层分离），便于跟随上游更新与许可审计。
2. **数据零转换**：MINS 经 `ros2 bag play` 订阅消费（与车端在线订阅形态一致）；iKalibr 经 rosbag2_cpp 直读。从 bag 到算法全程 ROS2 Humble 消息格式，车端在线阶段无需二次适配。
3. **先验/配置生成器是核心资产**：输入车辆侧现有格式，输出两算法全部配置。方案文档 W3 的"全车分组配置生成器"由它演进而来，后续加传感器=加配置映射。
4. **结果回到 base_link 系统一 schema**：所有估计结果（IMU 系表达）经 T_base_imu≈identity 转回 base_link，写为与 calib yaml 相同的 `parent_frame/child_frame/transform` 结构，标注来源与协方差——为后续"候选版本审批写车"预留接口。
5. **双算法分歧不平均**：对比工具对 MINS vs iKalibr 差异超阈值的外参方向单独列出，按方案文档 2.5 的检查清单（时间、去畸变、激励、内参映射）定位，不在 PoC 内自动裁决。

**已与用户确认的事实（2026-12-10）**：
1. **IMU 语义**：`/imu/data` 发布前**已完整重表达到 base_link 系**（姿态+位置均已变换）→ T_base_imu=identity 成立，tf_static 外参直接作为 T_I_S 先验。校验脚本降级为"假设快速复核"而非门禁，但保留（重力方向 + RTK 航向一致性，防发布链路后续变更）。
2. **验证数据**：将按方案文档 §2.6 **重新采集专门标定路线**（转弯、掉头、加减速、结构化场景）；图像仍只有 `image_compressed`——用户确认这就是车端提供的原始图像形态（无 raw 可录）。压缩图像风险项保留，raw 需求撤回。
3. **图像时间戳语义**：**曝光起始时刻**。配置生成器显式记录该约定；两算法均按此约定处理固定时间偏移的常值偏差。
4. **IMU 噪声参数**（my call）：用户未提供手册 → 静止段估计 + iKalibr `ikalibr_imu_intri_calib`，新路线数据到位后重估；噪声初值灵敏度纳入对比实验。

**评审后的定夺项（my call，用户可纠正）**：

1. **V1 默认关闭 GNSS 更新**：calib 目录无 GNSS 天线杆臂外参（MINS 需要 p_IinG），用 identity 杆臂会注入系统性误差。`/fix` 仍保留在转换后 bag 中（供 IMU 帧校验用 RTK 航向 + 后续专项释放）。若下线数据可提供天线安装位置，则作为增强项再启用。
2. **surround 云角色（实测后修订）**：MINS 主链路**排除** surround 云，理由：①`lidar.do_calib_ext` 为全局开关，纳入 surround 会引入一个本不在 V1 范围内的待估外参，违背"只估 3 个目标"的设计；②其点云交织 4 个雷达源，MINS 基于索引的均匀时间去畸变会注入时间误差；③其位姿已依赖 4×Mid360 外参（V1 不估、显式假设未变化），偏差会传入共享地图。surround 云保留在转换后 bag 中，仅作为**诊断性 A/B 对照实验**（`max_n:2`、lidar1=surround、T_imu_lidar1=identity、`do_calib_ext:false` 对照组）验证 identity 假设，不作交付物。iKalibr 中始终不参与（逐点时间为 epoch 纳秒、无通用 PointCloud2 加载器）。
3. **IMU 单位约定从数据自检**：静态段重力幅值 ≈9.8 m/s² 判定加速度单位；角速度静止读数判定量纲。单位确认后选 iKalibr 对应 IMU 类型变体（7 种）。
4. **IMU 噪声参数**：优先用车端/手册提供值；无则用 iKalibr `ikalibr_imu_intri_calib` 工具 + 静止段估计（30s 数据偏短，多段数据补回后重估），初值灵敏度作为对比实验的一部分。
5. **压缩图像损失风险**：bag 仅含 `image_compressed`（有损压缩）。V1 接受该损失并记录为已知风险项；若后续可改录制 raw 图像，在补采数据时一并解决。

## 六、验收口径（V1）

1. **链路**：同一 bag 上 MINS 与 iKalibr 均完整运行、产出 3 个目标外参与不确定性输出。
2. **稳定性**：结果围绕下线外参收敛、无依据不跳变（以多段数据到位后的段间差异复核）。
3. **双算法一致性**：MINS 与 iKalibr 的同目标外参差异给出量化对比与解释；不可解释的超阈差异列为待排查项而非成功。
4. **可观测性**：MINS 协方差/std、iKalibr Hessian 的弱可观方向与结果不确定性一致。
5. 文档第三章的量化指标（≤0.1°/20mm 等）待多段独立数据补齐后冻结，本 PoC 不预先承诺。

## 七、遗留待核实项（已大幅收窄）

- ~~AT128 点云字段~~（已核实：`timestamp` f64@18 epoch 秒、与 PANDAR_XT_POINTS 完全匹配、开箱可用）
- ~~本机环境~~（已核实：MINS rosfree 本机构建、iKalibr 走 Docker 镜像）
- 相机快门类型（GS/RS）→ 决定 iKalibr 相机加载变体（V1 先按 GS 假设，`SENSOR_IMAGE_COMP_GS`；若厂商手册表明 RS 则换 RS_FIRST/MID/LAST 变体）
- front_wide 的 equidistant4 拟合残差（实现时验证，预去畸变为兜底）
- surround 云瞬时性（逐帧 vs 累积）→ 仅影响诊断性 A/B 对照实验的解释，不影响主链路

## 八、开放问题

- **新采集专门路线的 A/B 片段划分**：用户确认将按方案文档 §2.6 重新采集专门标定路线（含转弯/掉头/加减速/结构化场景），A/B 留出验证以新数据为准；现有 30s bag（hg_data_00047）仅作开发调试。采集到位后确定调参片段与留出片段的具体划分。
- `/chassis_info` 车速是否需要包装成轮速里程计作为 MINS 辅助（V1 暂不用，留作增强项）。
- 相机快门类型（GS/RS）与读出时间——若为 RS，iKalibr 变体选择与 readout 参数需专项确认（§七 遗留）。
