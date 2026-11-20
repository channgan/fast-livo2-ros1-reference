# FAST-LIVO2 里程计时间戳、话题直发与坐标系管理

适用版本为 `channgan/lio` 的 ROS 1 分支 `main`，代码基线为 `16611c7`。实机部署基线为 `channgan/eso-nmpc` 的 `怪象` 分支 `1570a6f`。以下为待实施、待验证的方案。

## 坐标系沿 LIO → SUPER → NMPC → 飞控的用途

以怪象实机跟踪一条 SUPER 轨迹为例。LIO 先估计飞机当前的位置和运动状态，SUPER 据此建图并规划未来的轨迹。NMPC 同时读取规划轨迹和当前状态，算出角速度与推力指令，交给 PX4 执行。下图为里程计改为直发后的消息流。

```mermaid
flowchart TD
    L["LIO"] -->|每个状态样本发布一次| O["/super_nmpc/real/odometry"]
    L -->|map 中的注册点云| S["SUPER 建图与规划"]
    O -->|机体位姿| S
    S -->|map 中的多项式轨迹| A["nmpc_task_adapter"]
    A -->|ned 中的预测时域参考| N["NMPC"]
    O -->|高频状态反馈| N
    O -->|remap 订阅| V["MAVROS odom 插件"]
    V -->|MAVLink ODOMETRY| E["PX4 EKF2"]
    N -->|经 MAVROS 发送角速度与推力| C["PX4 角速度内环与控制分配"]
```

1. **LIO → SUPER：用机体位姿和点云建图。** LIO 将 `livox_imu` 的估计位姿按安装外参换算到飞控 IMU 处的 `base_link`。`/super_nmpc/real/odometry` 的 `pose` 表示机体在局部 `map` 中的位置和朝向，`twist` 用机体前、左、上（FLU）表达。另一路 `/super_nmpc/real/cloud_registered` 给出障碍点在同一 `map` 中的位置。SUPER 内部的 **ROG-Map** 按点云采样时间查找机体位姿，再用 `base_link` 到 `lidar` 的偏移确定激光射线起点。射线终点直接取已注册的点，由此更新空间的占用状态。[ROG-Map 点云和位姿处理](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/SUPER/rog_map/include/rog_map_ros/rog_map_ros1.hpp#L140-L193)
2. **SUPER → NMPC：从地图生成未来的参考轨迹。** SUPER 的规划器在 ROG-Map 上搜索路径、生成走廊，并在 `map` 中输出多项式轨迹 `/planning_cmd/poly_traj`。现有的 `nmpc_task_adapter` 按 NMPC 的预测时域采样，把位置、速度、加速度和偏航等参考量换到控制器的局部 NED 轴向，消息标为 `ned`。经参考仲裁后，求解器从 `/nmpc/in/trajectory_setpoint` 读取轨迹。这里保留任务适配器，它承担轨迹采样和仲裁。本次拟移除的是上游转发里程计的状态适配器。[规划器与 ROG-Map](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/SUPER/super_planner/src/super_core/super_planner.cpp#L35-L55) · [轨迹采样与换轴](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/nmpc/ros1/eso_nmpc_cpp/include/eso_nmpc_cpp/planner_polynomial.hpp#L95-L126) · [求解器订阅入口](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/nmpc/ros1/eso_nmpc_cpp/src/eso_nmpc_cpp_node.cpp#L1279-L1281)
3. **LIO → NMPC：用当前状态跟踪同一条轨迹。** NMPC 也直接订阅 `/super_nmpc/real/odometry`。它把 `map` 中的位置转换到与参考轨迹相同的局部 NED 轴向，用里程计姿态把 `base_link` 中的线速度转到世界系后再换到 NED，机体角速度则从 FLU 换到前、右、下（FRD）。这样，求解器可以在同一坐标约定下比较实际位置、速度与未来参考，算出本周期控制量。即使 PX4 关闭外部速度融合，NMPC 仍需 LIO 发布速度。[实机反馈话题重映射](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/super_nmpc_real/launch/real_native_nmpc.launch#L50-L55) · [状态换轴](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/nmpc/ros1/eso_nmpc_cpp/src/eso_nmpc_cpp_node.cpp#L170-L199)
4. **NMPC → 飞控：执行角速度和推力指令。** NMPC 将期望的机体三轴角速度和归一化总推力发布到 `/mavros/setpoint_raw/attitude`。发布端把 FRD 角速度转为 ROS 接口要求的 FLU，MAVROS 再按飞控协议转回 FRD。消息设置 `IGNORE_ATTITUDE`。PX4 跟踪角速度目标，并通过控制分配把力矩与总推力落实到电机。[控制消息构造](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/nmpc/ros1/eso_nmpc_cpp/src/eso_nmpc_cpp_node.cpp#L222-L243) · [控制发布话题](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/nmpc/ros1/eso_nmpc_cpp/src/eso_nmpc_cpp_node.cpp#L1295-L1301)

**飞控的外部里程计观测来自同一份 LIO 状态。** MAVROS 的 `odom` 插件通过 remap 订阅 `/super_nmpc/real/odometry`，按静态 TF 换轴后向 PX4 发送 MAVLink `ODOMETRY`。只有发往飞控的报文经过这次转换。SUPER 和 NMPC 都直接收到 LIO 发布的 `map/base_link` 消息。PX4 EKF2 按本方案融合水平位置、高度和偏航，水平航向参考沿用本次 LIO 的初始化结果。[MAVROS 里程计编码](https://github.com/mavlink/mavros/blob/1.20.1/mavros_extras/src/plugins/odom.cpp#L203-L263) · [PX4 外部偏航融合](https://github.com/channgan/apx/blob/cy-sage-1.17/src/modules/ekf2/EKF/aid_sources/external_vision/ev_yaw_control.cpp#L147-L185)

## 时间戳约定

每条消息的 `header.stamp` 表示**消息中的状态对应的物理时刻**。同一次 LIO 更新发出的两份位姿共用一个时间戳。IMU 将状态向前传播后，高频里程计使用传播终点的时间戳。前提是雷达与 IMU 的采样时间已经对齐，并已映射到机载 ROS 使用的时间基准。

| 输出话题 | 状态对应时刻 | 当前实现与处理 |
|---|---|---|
| `/aft_mapped_to_init` | 本轮 LIO 更新时刻。纯 LIO 模式取扫描末，LIVO 模式取本轮对齐的图像时刻 | 已使用 `LidarMeasures.last_lio_update_time`，作为同轮位姿的时间基准 |
| `/mavros/vision_pose/pose` | 与同轮 `/aft_mapped_to_init` 相同 | 当前使用 `ros::Time::now()`，应复用主里程计的 `header.stamp` |
| `/LIVO2/imu_propagate` | 当前状态传播到的最新 IMU 采样时刻 | 已使用 `newest_imu.header.stamp`，该时间已计入 `imu_time_offset` 修正 |

例如，扫描在 10.000 s 结束，配准在 10.035 s 完成，IMU 又将状态传播到 10.040 s。此时主里程计和同轮 MAVROS 位姿均应标记 **10.000 s**，传播后的高频里程计应标记 **10.040 s**。

## 位姿话题的时间戳改动

`/mavros/vision_pose/pose` 是 LIO 另行发布的位姿接口。怪象实机的 EV 走 MAVROS 的 `odom` 插件，其默认订阅名为 `/mavros/odometry/out`，按本方案重映射到共享里程计话题。要让位姿接口也继承同轮状态时间，在 `src/LIVMapper.cpp` 的 `LIVMapper::publish_mavros()` 中替换以下一行。

```diff
-  msg_body_pose.header.stamp = ros::Time::now();
+  msg_body_pose.header.stamp = odomAftMapped.header.stamp;
```

`handleLIO()` 在同一线程中先调用 `publish_odometry()`，随后调用 `publish_mavros()`，因此可直接复用本轮已经写好的 ROS 时间戳，秒和纳秒字段都一致。高频传播由独立回调处理，继续读取其自身的 IMU 采样时间。[调用顺序](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/LIVMapper.cpp#L430-L472) · [位姿发布函数](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/LIVMapper.cpp#L1380-L1406) · [高频输出时间戳](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/LIVMapper.cpp#L645-L663)

## LIO 单次发布，SUPER、NMPC 和 MAVROS 共同订阅

地下无 GNSS 的实机方案采用 LIO 的局部航向作为共同参考。保留重力对齐，把 LIO 已建立的局部世界系直接命名为 `map`，其水平轴方向由本次初始化确定。PX4 通过外部里程计（EV）融合偏航。启动时取消根据飞控航向计算地图偏航差的步骤，也省去将整帧注册点云再按这个角度旋转的计算。

| LIO 发布的话题 | 消费者 | 消息内容与时间戳 |
|---|---|---|
| `/super_nmpc/real/odometry` | SUPER、NMPC、启用 EV 传输的 MAVROS | 每个高频状态样本只发布一条 `nav_msgs/Odometry`。`header.frame_id=map`，`child_frame_id=base_link`，`header.stamp` 取最新参与传播的 IMU 采样时间 |
| `/super_nmpc/real/cloud_registered` | SUPER 建图 | `sensor_msgs/PointCloud2`，注册点坐标已在 LIO 世界系中，帧名填 `map`，时间戳取对应的 LIO 更新时刻 |

### MAVROS 如何订阅和换轴

在 `src/super_nmpc_real/launch/real_mavros.launch` 定义 `/mavros` 的 `<node>` 内加入以下一行，作用域只覆盖这个节点。ROS 将插件的默认订阅名解析为 LIO 已经发布的话题，消息类型仍为 `nav_msgs/Odometry`。`/mavros/local_position/odom` 保留为飞控回传接口。当前机型的 `px4_external_rate_divider=1`，逐个有效样本发送与原有频率策略一致。[当前机型频率配置](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/lio_state_adapter.yaml#L22-L28)

```xml
<remap from="/mavros/odometry/out" to="/super_nmpc/real/odometry"/>
```

`frame_id` 声明数值所属的坐标系。自定义话题也可使用 tf2，由发布端或订阅端按源帧、目标帧和时间执行转换。改话题名或填写帧名本身都不会改变数值。当前实机接口的行为如下。

| 接口 | 输入约定 | 谁执行转换 |
|---|---|---|
| MAVROS 里程计订阅 | `pose` 为飞控 IMU 在 `map` 中的位姿，`twist` 为该点在 `base_link`（前、左、上）中的线速度和角速度 | `odom` 根据父、子帧名分别查询 `map → map_ned`、`base_link → base_link_frd`，编码为 `LOCAL_FRD/BODY_FRD`。自定义帧名须有通往插件目标帧的 TF。插件在这里换轴，传感器原点到飞控 IMU 的位置和速度换算由 LIO 完成。 |
| `/mavros/setpoint_raw/attitude` | NMPC 在 `body_rate` 填 ROS 机体 FLU 角速度，`thrust` 填归一化总推力 | `setpoint_raw` 固定将角速度由 `(x,y,z)` 转成 `(x,−y,−z)`。`header.frame_id` 不参与这个选择。 |

[实机 MAVROS 节点](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/super_nmpc_real/launch/real_mavros.launch#L9-L23) · [里程计插件源码](https://github.com/mavlink/mavros/blob/1.20.1/mavros_extras/src/plugins/odom.cpp#L203-L253) · [角速度指令插件源码](https://github.com/mavlink/mavros/blob/1.20.1/mavros/src/plugins/setpoint_raw.cpp#L260-L278)

### 里程计的参考点和轴向

按当前安装配置，`base_link` 原点位于飞控 IMU，机体采用前、左、上（FLU）。在 LIO 的高频传播回调里复用现有安装外参，将雷达 IMU 位姿换算到这一参考点。位置和完整姿态在 `map` 中表达；线速度先加上杆臂项，再转入机体系填入 `twist.linear`；角速度转入相同机体系填入 `twist.angular`。杆臂向量从雷达 IMU 指向飞控 IMU，叉乘的角速度和杆臂须在同一坐标系表达。可复用 `canonicalState()` 并令地图对齐为单位变换。沿用当前协方差配置，包含偏航观测方差。MAVROS 负责发往 PX4 时的固定轴向转换。点云在原点云发布回调处理，高频回调只处理里程计。[安装外参配置](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/lio_state_adapter.yaml#L1-L39) · [状态变换实现](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/super_nmpc_real/include/super_nmpc_real/state_adapter_core.hpp#L98-L122) · [MAVROS 帧配置](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/super_nmpc_real/launch/real_mavros.launch#L19-L22)

### 启动顺序与部署改动

1. 本方案采用 `EKF2_EV_CTRL = 11`，即水平位置（1）+ 高度（2）+ 偏航（8）。PX4 关闭外部速度融合，LIO 仍在同一条里程计消息中发布完整机体系速度，供 NMPC 做反馈。将来若决定同时融合外部速度，可再开启 bit 2（掩码值 4），得到 15。[PX4 外部观测融合说明](https://docs.px4.io/v1.17/en/advanced_config/tuning_the_ecl_ekf#external-vision-system)
2. LIO 初始化并产生有效状态后才发布共享里程计。当前实机 `navigation_core.launch` 经 `real_mavros_control.launch` 启动 MAVROS，外层已强制启用 `odom` 并设置最终插件白名单，正式飞行沿用此配置。如需只运行机载规划和控制而关闭 EV 数据传输，应在实际生效的 MAVROS 启动配置中关闭 `odom` 订阅，同时保持共享话题供 SUPER 和 NMPC 使用。`EKF2_EV_CTRL` 单独控制飞控融合哪些观测。[实机入口](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/launch/navigation_core.launch#L4-L9) · [插件选择](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/super_nmpc_real/launch/real_mavros_control.launch#L11-L26)
3. 收到观测后，在融合稳定后核对 `estimator_status_flags` 中 `cs_ev_pos`、`cs_ev_hgt`、`cs_ev_yaw` 为真，`cs_ev_vel` 为假，并核对 `estimator_aid_src_ev_yaw` 的近期融合记录。此版本在 `LOCAL_FRD` 分支启动 EV yaw 时会将 EKF 航向重置到外部观测，同时设置 `ev_yaw=true`、`yaw_align=false`。这里用 `cs_ev_yaw` 判断外部偏航是否启用。[飞控航向融合实现](https://github.com/channgan/apx/blob/cy-sage-1.17/src/modules/ekf2/EKF/aid_sources/external_vision/ev_yaw_control.cpp#L147-L185)
4. 切换正式话题时，由 `/laserMapping` 接管原适配层输出，保证每个正式话题只有一个发布者。迁移启动流程依赖的机体系角速度 `/lio/body_gyro`（沿用 `base_link` 的 FLU 轴向）和 `/super_nmpc/real/state_healthy`。NX 部署沿用上游提交加补丁的构建方式，发布端改动需同步到 `fast_livo.patch` 并更新锁定哈希。[发布者检查](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/tools/navigation_check.py#L225-L239) · [部署清单](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/sources.lock.json)
5. 将 `navigation_check.py` 的航向检查改为核对选定的 EV 融合项，保留时间戳、静态 TF、安装姿态和状态有效性检查。图检查只在共享话题上确认 `/laserMapping` 是唯一发布者，启用 EV 传输时确认 `/mavros` 已订阅。同步移除旧 EV 话题采样、对齐文件依赖以及二次启动适配层的步骤，控制指令话题继续独立检查。`fcu_probe.py` 的融合状态判断也应覆盖 `cs_ev_yaw` 和 `cs_ev_vel` 的预期值。[现有飞控融合检查](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/tools/fcu_probe.py#L85-L92) · [采样话题](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/tools/navigation_check.py#L130-L142) · [原启动与图检查](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/tools/navigation_check.py#L210-L255) · [原两阶段启动](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/tools/start_navigation.sh#L183-L209)

## 坐标系统一管理（ROS 1 tf2）

用一份机型外参 YAML 保存机身、雷达 IMU 和激光测量原点之间的安装关系，用 tf2 展示和查询整棵坐标树。每条边指定唯一发布者。对 SUPER、NMPC 继续提供标准里程计和注册点云，二者共用地图坐标。下图是拟实施的结构，`livox_imu`、`lidar` 是建议的物理帧名，上线时需核对驱动的 `frame_id` 和现有订阅检查。[ROS 坐标系约定](https://www.ros.org/reps/rep-0105.html)

```mermaid
flowchart TD
    M["map"] -->|LIO 动态位姿| B["base_link"]
    B -->|安装外参| I["livox_imu"]
    I -->|设备内部外参| L["lidar"]
    M -->|MAVROS 固定轴向| N["map_ned"]
    B -->|MAVROS 固定轴向| F["base_link_frd"]
```

### 哪些模块会复用这棵坐标树

按一次飞行的数据流看，LIO 产生动态的 `map → base_link`，SUPER 和 NMPC 从共享里程计取得这份位姿。雷达的两段安装外参同时服务于 LIO 和 ROG-Map。MAVROS 的里程计插件则直接查 TF，取得发往 PX4 所需的固定轴向旋转。

| 链路与用途 | 用到的坐标关系 | 已有实现与最省改动的接法 |
|---|---|---|
| LIO 去畸变与点云注册 | `livox_imu → lidar`，以及扫描期间 IMU 在 `map` 中的位姿 | LIO 已在启动时加载雷达相对内置 IMU 的外参，用于去畸变和把激光点注册到世界系。拟从同一份标定配置加载外参并发布静态 TF，逐点计算继续使用缓存矩阵。[外参加载](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/LIVMapper.cpp#L128-L159) · [点云注册](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/LIVMapper.cpp#L665-L688) |
| LIO 输出飞控 IMU 处的状态 | `base_link → livox_imu` 与动态的 `map → base_link` | 拟将现有参考点换算移入 LIO 发布端，按安装外参计算飞控 IMU 的位姿和含 `ω × r` 的线速度。同一份算出的位姿、同一采样时间用于发布里程计和广播动态 TF。[参考点换算](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/super_nmpc_real/include/super_nmpc_real/state_adapter_core.hpp#L98-L122) |
| SUPER / ROG-Map 确定激光射线起点 | `base_link → livox_imu → lidar` 的合成平移，加上点云时刻的机体位姿 | 当前从参数 `raycast_origin_body_m` 读激光原点。拟在启动配置准备阶段由两段外参合成该值，传给 `/fsm_node/raycast_origin_body_m`。收到点云后仍从已有里程计缓存按时间取机体位姿，把射线起点放进 `map`。注册点已在 `map` 中，可直接作为终点。[读取参数](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/SUPER/rog_map/include/rog_map_ros/rog_map_ros1.hpp#L424-L441) · [按点云时间确定射线起点](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/SUPER/rog_map/include/rog_map_ros/rog_map_ros1.hpp#L135-L164) |
| SUPER 轨迹 → NMPC 跟踪 | 轨迹与机体位姿共用 `map`，实测速度在 `base_link` 中表达 | `nmpc_task_adapter` 从规划轨迹采样 NED 参考，NMPC 从里程计取得姿态、速度并在控制器入口换轴。保持现有订阅和换轴代码，控制循环无需等待动态 TF。[轨迹采样](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/nmpc/ros1/eso_nmpc_cpp/include/eso_nmpc_cpp/planner_polynomial.hpp#L95-L126) · [反馈换轴](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/nmpc/ros1/eso_nmpc_cpp/src/eso_nmpc_cpp_node.cpp#L170-L199) |
| MAVROS → PX4 外部里程计 | `map → map_ned`、`base_link → base_link_frd` | ROS 1 `odom` 插件已按消息的父、子帧名查询这两条 TF，分别换算位姿和机体系速度。PX4 接收换轴后的 MAVLink 观测。另一路 `setpoint_raw/attitude` 对角速度固定执行 FLU → FRD 换轴。[里程计查 TF](https://github.com/mavlink/mavros/blob/1.20.1/mavros_extras/src/plugins/odom.cpp#L203-L253) · [角速度指令换轴](https://github.com/mavlink/mavros/blob/1.20.1/mavros/src/plugins/setpoint_raw.cpp#L260-L278) |
| 启动检查、RViz 与 rosbag 复盘 | 两条 MAVROS 静态边、`map → base_link`、`base_link → lidar` | `navigation_check.py` 已查两条 MAVROS 静态边并核对旋转和零平移。拟在地面验收中将 `base_link → lidar` 的平移与 ROG-Map 的实际参数比对，并按里程计时间戳比对动态 TF 和 `pose`。录制 `/tf` 与 `/tf_static` 后，回放能重建当次运行的坐标关系。[现有启动检查](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/tools/navigation_check.py#L210-L219) |

例如，同一颗 MID360S 仅更换支架且内部外参已验证时，复用该设备的内部外参，重新标定雷达 IMU 相对 `base_link` 的安装外参。按此方案重新启动时，LIO 用新外参换算飞控 IMU 的状态，静态 TF 显示新的安装位姿，ROG-Map 的射线起点也由新外参算出。今后加双目时，可把标定好的相机光学帧挂入同一棵树，按图像采样时刻查询相机在 `map` 中的位姿。若 VIO 自行初始化世界系，还需单独建立该世界系与 LIO `map` 的关系。

### 碰撞后如何处理 IMU 校准和安装外参

先检查飞控、MID360S 和支架有没有松动或变形，把机架和传感器固定好再校准。`base_link` 的原点取飞控 IMU 的测量中心，轴向按机架的前、左、上定义。检查时分别确认传感器本身的读数、飞控板相对机架的装向，以及激光雷达相对 `base_link` 的安装关系。

| 碰撞后的情况 | 对应处理 |
|---|---|
| 安装位置与朝向确认没变，只需重做飞控陀螺仪或加速度计校准 | 在 QGroundControl 的 Sensors 中校准对应传感器，继续沿用已核实的 LIO 安装外参和 TF。陀螺仪校准时让机体静止，加速度计按 QGC 提示分姿态静置。[PX4 陀螺仪校准](https://docs.px4.io/v1.17/en/config/gyroscope) · [PX4 加速度计校准](https://docs.px4.io/v1.17/en/config/accelerometer) |
| 飞控板重新固定后装向有变化 | 按机架方向重设 PX4 的 `SENS_BOARD_ROT`，重做加速度计校准，小的安装角偏差可按需做水平校准。装向设置使 PX4 输出继续按机体轴向表达。如果这次修正明显改变了旧标定用到的飞控机体轴向，用双 IMU 脚本复核原安装外参。若飞控 IMU 的测量中心也移了，重新测量它相对雷达的位置，更新 LIO 安装外参的平移。[PX4 飞控安装方向](https://docs.px4.io/v1.17/en/config/flight_controller_orientation) · [水平校准](https://docs.px4.io/v1.17/en/config/level_horizon_calibration) |
| MID360S 整体相对机架移位或转动 | 复测并更新 `orientation_imu_base_wxyz`、`translation_imu_base` 中受影响的量。按坐标树复用方案，部署时由同一份外参生成 `base_link → livox_imu` 和 ROG-Map 的射线起点。同一颗雷达仅随支架移动时可沿用该设备已验证的内部外参。首次装机、更换雷达或碰撞后怀疑设备内部几何变化时，两段都复测。若设备本体受损或静止时仍持续出现异常读数，先排查硬件。[现有安装外参](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/lio_state_adapter.yaml#L29-L39) |

飞控在 QGC 中的校准与 MID360S 的 LIO 初始化各用各自的 IMU。MID360S 固定好后保持机体静止，重新启动 LIO，让它用雷达 IMU 的加速度样本初始化重力方向。地面复核时拆桨并保持飞控锁定。水平放置检查 QGC 的水平显示，分别缓慢转动各轴检查姿态变化方向，在 RViz 观察静止墙面是否重合。更新过安装外参时，再对照 `base_link → lidar` 的平移和 ROG-Map 的射线起点参数。[LIO 初始化代码](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/IMU_Processing.cpp#L104-L148)

### 用同一个脚本标定设备内部外参与机架安装外参

HKU MaRS Lab 的 **LI-Init** 读取原始激光点云和一颗 IMU。先静置建立初始地图，再做有足够轴向激励的运动。工具把激光里程计估计的运动与 IMU 数据对齐，求出激光到该 IMU 的旋转、平移和相对时间偏差，检查激励充足后完成初始化和细化，将结果写入 `result/Initialization_result.txt`。安装关系固定时，作者建议把结果回填 FAST-LIO2 的配置。上游 MID360 示例也使用内置 IMU 和配置文件里的固定外参。[LI-Init 采集流程](https://github.com/hku-mars/LiDAR_IMU_Init#3-run-your-own-data) · [结果如何复用](https://github.com/hku-mars/LiDAR_IMU_Init#6-run-fast-lio2-with-li-init-results) · [FAST-LIO2 MID360 配置](https://github.com/hku-mars/FAST_LIO/blob/main/config/mid360.yaml)

怪象实机有两段独立外参。下文用 `T_A_B` 表示把 B 帧的点变到 A 帧。L 是激光点云帧，I 是 MID360S 内置 IMU 帧，B 是以飞控 IMU 为原点的机体 FLU 帧。

| 标定对象 | 采集和求解 | 验证后的用途 |
|---|---|---|
| 激光 → 雷达内置 IMU，`T_I_L` | 用原始 `/livox/lidar` 和 `/livox/imu` 运行 LI-Init，估计这台雷达的旋转和平移，记录两路数据的相对时差 | FAST-LIVO2 的 `extrin_calib/extrinsic_R` 和 `extrinsic_T`，以及静态 TF `livox_imu → lidar` |
| 雷达内置 IMU → 飞控 IMU，`T_B_I` | 用 `/livox/imu` 和 `/mavros/imu/data_raw` 运行现有双 IMU 拟合方法 | LIO 发布端换算到飞控 IMU 参考点，以及静态 TF `base_link → livox_imu` |

**内部外参的厂家基准。** Livox 手册给出内置 IMU 在激光系的位置为 `(+11.00, +23.29, −44.12) mm`，IMU 的输出轴与点云轴同向。FAST-LIVO2 用 `p_I = R_I_L · p_L + t_I_L` 变换激光点。当前部署按这个方向填写 `R_I_L = 单位阵`、`t_I_L = (−11.00, −23.29, +44.12) mm`，YAML 用米。当前仓库将这一组标为厂家值。按雷达序列号保存厂家基准、实测候选和最终采用值，三者使用相同的变换方向。当前 FAST-LIVO2 启动时加载固定外参，实测在地面进行。[Mid-360S 手册第 22 页](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf#page=22) · [实机配置](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/lio_mid360s.yaml#L1-L16) · [去畸变使用外参的方向](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/IMU_Processing.cpp#L497-L526)

**每次装机、碰撞后复测和更换支架，走同一个入口。** 拟将机载标定会话采用的 `fit.py`、采集格式与复测逻辑收入 ROS 1 部署仓库，对外统一为 `tools/calibrate_extrinsics.py`。现有 Git 基线有 11 月 16 日和 18 日的结果报告，11 月 18 日报告记录了采集文件和 `fit.py` 的 SHA256，两次报告的脚本哈希不同。实现时先找回与 11 月 18 日报告相符的脚本和原始采集，用固定版本复现该报告的结果，再确定此后的统一版本和输入格式。[11 月 16 日报告](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/imu_extrinsics_candidate_20261116.json) · [11 月 18 日脚本与数据记录](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/imu_extrinsics_candidate_20261118.json#L162-L175)

现有地面报告覆盖第二段。11 月 18 日两组独立数据的双 IMU 旋转结果相差约 `0.03°`，杆臂结果相差约 `2.5 mm`。这两项衡量机架安装外参的地面重复性。雷达内部外参另用点云和内置 IMU 求解、验证并出具结果。[双 IMU 复测与误差报告](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/imu_extrinsics_candidate_20261118.json#L63-L103)

#### 统一脚本的命令和执行流程（拟实现）

**现场只启动一次脚本，独立做两轮动作。每轮动作同时为两段外参提供数据。** 拟用命令 `python3 tools/calibrate_extrinsics.py`，默认标定两段。已有 A、B 包时，同一入口用 `--bags A.bag B.bag` 直接重算。

1. **第一轮 A。** 按提示静置、做多轴运动、保存。脚本将原始点云、雷达内置 IMU 和飞控 IMU 同时录入 `A.bag`。两段外参共用这段运动。
2. **第二轮 B。** 保持安装关系，在同一脚本的下一步重新静置、重复动作并保存。三路数据同时录入独立的 `B.bag`。
3. **结束采集。** 脚本自动从 A 求出两段候选，用 B 验证 A 的两段候选，再从 B 独立估计两段，比较重复性。最终只显示一次结果汇总和应用提示，分别列出每段候选是否通过。

| 阶段 | 脚本具体做什么 | 操作者看到什么 |
|---|---|---|
| 采集 | 两次独立采集 A、B，每个 bag 同时录原始点云、雷达内置 IMU 和飞控 IMU。停录后检查所需话题、时间覆盖和可读性。 | 拆桨并锁定飞控，在可见墙角、地面等不同朝向固定表面的场地先静置，再让机架做多轴正反向转动并改变转速，配合适量平移。重新开始动作录 B。 |
| 输入检查 | 核对点云为原始激光坐标、驱动外参和逐点时间单位。分别检查激光与内置 IMU、两颗 IMU 的采样时钟及重叠区间。双 IMU 求解统一为 rad/s 和 m/s²，LI-Init 按其接口配置实测静止加速度模长。 | 显示三个话题、实际消息类型、频率、帧名和加速度单位。上游明确列出 MID360，MID360S 使用前须用当前 ROS 1 驱动的原始 bag 验证消息解码、点时间和回放。 |
| 求解 | 内部外参调用 LI-Init。机架安装外参接入现有双 IMU 求解器。在 A、B 每个包上都运行两个求解器。分别报告每段的时间偏差、多轴激励和跨包的旋转差、平移差。 | 显示各段估计质量和需要补充的运动。若当前后端提供实时激励提示，在录包时显示。 |
| 独立验证 | 固定 A 估出的内部外参，在 B 上分别用厂家值和候选值回放同一套 LIO，保持相同的时间处理、滤波参数和数据区间。对比转动时固定平面的点到平面残差或墙面厚度，结合独立拟合的重复性判断小杆臂能否分辨。用 A 的双 IMU 外参预测 B 的陀螺和加速度读数，同时对照实测安装尺寸。 | 每段分别显示重复性、留出数据指标和采用依据。内部外参激励不足、结果不重复或差异落在测量波动内时，保留当前值并记录原因。 |
| 写入与应用 | 保存原始 bag、脚本版本、报告和候选。配置对每段分别记录当前值、候选值、验证结果和采用来源。确认应用后备份并原子替换同一份机型 YAML。下次启动用采用的 `T_I_L` 生成 LIO 内部外参，用 `T_I_B = (T_B_I)⁻¹` 生成现有发布端所需的安装外参，两段同时供静态 TF 和 ROG-Map 使用。 | 显示本次将更新的段、保留的段以及组合后激光原点在机体内的位置。 |

两段组合为 `T_B_L = T_B_I · T_I_L`，其平移即 ROG-Map 的 `raycast_origin_body_m`。如另用原始点云与飞控 IMU 直接求出 `T_B_L`，可将直估结果与两段组合交叉核对。[LI-Init 输出方向](https://github.com/hku-mars/LiDAR_IMU_Init/blob/main/src/laserMapping.cpp#L709-L725)

对时间已经匹配、单位已统一的理想样本，令 `r` 为从飞控 IMU 中心指向雷达 IMU 中心的向量，用机体 B 表达。拟合的刚体关系为 `R_BI f_I − f_B = α_B × r + ω_B × (ω_B × r)`，其中 `f` 为加速度计比力。两次采集可分别估计各自的时间偏移、零偏等干扰量，用 A 的几何解验证 B 时固定旋转和杆臂。静止段用于核对单位与偏置，杆臂依靠多轴转动来辨识。

现场采集与已有 bag 回放共用读包、求解、验收和输出函数。脚本无须启动 SUPER、NMPC 或电机。运行时用机型配置提供话题、单位、厂家基准、各段当前采用值和验收容差。两段拟合得到的相对时间偏移分别记入报告，运行时补偿须根据各自时间链路验证。验收容差按多次重复采集与实测杆臂确定，11 月 18 日的一次重复性结果用于回归对照。

已有的 `motion_a.npz`、`motion_b.npz` 和 `scripts/fit.py` 在报告中有 SHA256。第一次接入时先用原始 NPZ 验证拟合，再核对新 bag 提取的数据是否使用相同字段、单位和时间约定。完成这两步后，现场录包和离线重算就能调用同一套求解代码。[原始数据及脚本标识](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/imu_extrinsics_candidate_20261118.json#L162-L175) · [实机 MAVROS 遥测配置](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/super_nmpc_real/scripts/configure_telemetry.py) · [MAVROS 的 HIGHRES_IMU 转换](https://github.com/mavlink/mavros/blob/1.20.1/mavros/src/plugins/imu.cpp#L363-L388)

### Frame ID 对照表

按上方 TF 树查阅各坐标系的原点、轴向和维护者。模块之间怎样使用这些帧见文首的消息链路。发布 `Odometry` 与广播 TF 是两个独立操作，每条 TF 边只指定一个发布者。

| Frame ID | 原点和轴向 | 父帧、变换类型和维护者 | 状态 |
|---|---|---|---|
| `map` | LIO 静止初始化时 MID360S 内置 IMU 测量中心所在的空间位置。Z 向上，水平朝向由本次初始化确定 | 项目局部根帧，由 LIO 建立 | 下游已使用，拟直接采用 LIO 世界系 |
| `base_link` | 飞控 IMU 位置，X 前、Y 左、Z 上（FLU） | `map`，动态，拟由 LIO 按状态采样时间广播 | 下游已使用，拟由 LIO 接管输出 |
| `livox_imu` | MID360S 内置 IMU 的测量原点与传感器轴 | `base_link`，静态，机型安装标定 | 建议新增的物理帧名 |
| `lidar` | MID360S 激光测量原点与激光轴 | `livox_imu`，静态，按设备序列号管理内部外参 | 建议新增的物理帧名 |
| `map_ned` | 与 `map` 同原点，采用 NED 轴向约定。相对 `map` 交换 X/Y、反转 Z，绝对北向随航向参考而定 | `map`，固定旋转，MAVROS | 当前部署已检查 |
| `base_link_frd` | 与 `base_link` 同原点，X 前、Y 右、Z 下（FRD） | `base_link`，固定旋转，MAVROS | 当前部署已检查 |

初始化后，`map` 原点固定在启动处，`base_link` 随飞控 IMU 运动。两颗 IMU 之间有安装偏移，因此直发里程计的初始位置等于这段偏移在 `map` 中的表达，可以非零。SUPER 的轨迹和 NMPC 反馈使用同一地图参考及机体参考点时，平移 `map` 原点不会改变位置跟踪误差。重力对齐只旋转坐标轴，地面高度也不会被自动设为零。[LIO 状态初值](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/include/common_lib.h#L126-L135) · [重力对齐实现](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/LIVMapper.cpp#L249-L262)

[现有帧配置](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/lio_state_adapter.yaml#L4-L21) · [MAVROS 静态轴向核对](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/tools/navigation_check.py#L210-L219)

### 现有源码和 rosbag 里还会看到的名称

| 现有标记 | 出现位置 | 读数时的含义 |
|---|---|---|
| `livox_frame` | Livox 驱动启动参数，适配层也用它校验 IMU 消息 | 当前驱动标签。激光测量原点和内置 IMU 原点仍按两段物理外参处理；发布新的静态 TF 不会自动修改驱动消息头。 |
| `world` | `/LIVO2/imu_propagate.header.frame_id` | 原始高频里程计的局部世界系。当前 `child_frame_id` 为空，`twist.linear` 填的是世界系速度；发布规范接口时需要换参考点并转到机体系。 |
| `camera_init` | `/aft_mapped_to_init.header.frame_id`、`/cloud_registered.header.frame_id` | LIO 建图世界系的历史名称；即使纯 LIO 关闭相机，仍会出现。新方案取同一局部世界系作为 `map`。 |
| `aft_mapped` | `/aft_mapped_to_init.child_frame_id` | 配准更新后状态的子帧，来源为 LIO 估计状态。换到 `base_link` 时应应用飞控 IMU 安装外参。 |
| `ned` | NMPC 轨迹参考消息的 `header.frame_id` | 控制器对轨迹输入检查这个字符串。规范里程计仍用 `map/base_link`；这两个消息接口有各自的帧约定。 |
| `drone` | ROG-Map 可选的机体 TF 子帧 | 实机规划配置 `publish_body_tf: false`，因此这条可视化 TF 在该配置下关闭。 |

MAVLink 的 `MAV_FRAME_LOCAL_FRD`、`MAV_FRAME_BODY_FRD` 是报文中的枚举值。ROS 消息头使用上表的字符串；MAVROS 负责在两个接口之间转换。[LIO 高频输出](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/LIVMapper.cpp#L646-L663) · [配准位姿](https://github.com/channgan/lio/blob/16611c7013d9b1ae3c3a931a68371e898ece2236/src/LIVMapper.cpp#L1380-L1397) · [驱动配置](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/launch/lidar.launch#L2-L12) · [NMPC 轨迹入口](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/nmpc/ros1/eso_nmpc_cpp/src/eso_nmpc_cpp_node.cpp#L134-L145) · [ROG-Map 可选 TF](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/SUPER/rog_map/include/rog_map_ros/rog_map_ros1.hpp#L195-L209)

**外参只录入一次。** 约定 `T_A_B` 把 B 系坐标转换到 A 系；TF 中“父 A → 子 B”描述 B 在 A 中的位姿。现有 `orientation_imu_base_wxyz`、`translation_imu_base` 保存的是 `T_I_B`。以机体为父帧发布时应取逆，旋转用 `R_BI = R_IBᵀ`，平移用 `t_BI = −R_IBᵀ t_IB`。ROS 四元数字段顺序是 `x,y,z,w`，读取现有 `wxyz` 数组时按字段赋值。ROG-Map 的 `raycast_origin_body_m` 可从组合变换 `T_B_L = T_B_I · T_I_L` 的平移得到；按当前部署的厂家内部外参与双 IMU 安装候选计算为 (0.029738, 0.004707, 0.086282) m，与规划器配置值一致。它决定光线从机体的哪个位置发出，已注册到世界系的点云端点无需再平移一次。[安装外参](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/lio_state_adapter.yaml#L29-L39) · [当前部署的内部外参](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/deployment/ros1_flight_ws/config/lio_mid360s.yaml#L9-L12) · [ROG-Map 射线原点](https://github.com/channgan/eso-nmpc/blob/1570a6f169c9336a9f0ece1c4b2b8b35fa6270be/src/super_nmpc_real/config/real_planning.yaml#L23-L34)

**TF 管几何关系，发布端用这些关系计算消息。** LIO 用缓存的外参完成位姿换算和换参考点所需的杆臂速度补偿，再将线速度表达在子系中。这样每个 IMU 回调只做固定规模的运算，无需等待 TF 查询。机架水平中心附近的飞控 IMU 继续作为 `base_link` 原点；若将其与重心的微小高度差忽略，PX4 的 `EKF2_IMU_POS_*` 和 `EKF2_EV_POS_*` 可同取零。若后续计入该偏移，由于直发里程计已换算到飞控 IMU，两组填同一实际偏移（机体 FRD，单位 m）。[PX4 对 EV 与 IMU 杆臂的处理](https://github.com/channgan/apx/blob/cy-sage-1.17/src/modules/ekf2/EKF/aid_sources/external_vision/ev_pos_control.cpp#L58-L59)

地面验收时，在 RViz 将 Fixed Frame 设为 `map`，添加 TF、Odometry 和 PointCloud2。缓慢转动机架，静止墙面的注册点应基本重合，机体姿态应同步转动。先读出 ROG-Map 的射线起点参数，再观察激光帧在 `base_link` 中的位姿。比较参数的三个分量与 TF 输出的 Translation（米，FLU）。

```bash
rosparam get /fsm_node/raycast_origin_body_m
rosrun tf tf_echo base_link lidar
```

## 验收方法

在 ROS 1 终端核对实际连接，再用 rosbag 记录同一轮的 LIO 原始位姿、共享里程计、点云和飞控回传位姿。共享里程计只需录一次。以下命令使用仓库默认 IMU 话题，实机有重映射时替换为实际名称。

```bash
rostopic info /super_nmpc/real/odometry
rosnode info /mavros
rosbag record -O lio_timestamp_check.bag /aft_mapped_to_init /mavros/vision_pose/pose /LIVO2/imu_propagate /livox/imu \
  /super_nmpc/real/odometry \
  /super_nmpc/real/cloud_registered /mavros/local_position/odom /tf /tf_static
```

1. **同轮位姿**。按同一轮更新配对主里程计和 MAVROS 位姿，逐帧比较消息内的 `header.stamp.secs` 和 `nsecs`，要求差值为 **0 ns**。bag 的记录时间反映消息到达录制节点的时刻，应与消息头分开查看。
2. **高频传播**。启用 `uav/imu_rate_odom` 后，逐条将高频输出时间与 IMU 输入的 `header.stamp - imu_time_offset` 匹配。设有发布分频时，只需每个高频输出能对应到实际参与传播的一条 IMU 样本。
3. **飞控端核对**。如已接入 ROS 1/MAVROS，确认时间同步收敛后，在 ULog 查看 `vehicle_visual_odometry.timestamp_sample` 与 `timestamp`。前者是映射到飞控时钟的采样时刻，后者是飞控发布该消息的时刻。两者之差用于观察样本到达飞控时已有多久；上位机转发时保留状态时间戳，时钟域转换由接收链路处理。[PX4 接收实现](https://github.com/channgan/apx/blob/cy-sage-1.17/src/modules/mavlink/mavlink_receiver.cpp#L1311-L1358)
4. **共享话题与换轴**。在 `rostopic info` 中确认共享话题只有 `/laserMapping` 一个发布者。SUPER、NMPC 启动后应出现在订阅者列表，启用 EV 传输时还应看到 `/mavros`。确认里程计父、子帧为 `map/base_link`，注册点云为 `map`。在 PX4 控制台运行 `listener vehicle_visual_odometry` 或检查对应 ULog 消息，确认收到了本次运行的外部观测。手动抬高机体时，ROS 的 `pose.position.z` 增大，PX4 外部里程计的 `position[2]` 应减小。飞控回传的 `/mavros/local_position/odom` 是估计器输出，允许与外部观测存在差异。
5. **偏航融合**。在地面缓慢转动机体，确认 `cs_ev_yaw` 已置位并持续获得融合更新。把 LIO 与飞控回传的 `/mavros/local_position/odom` 按时间对齐，在同一 ROS 坐标约定下比较航向的变化方向和角度差，跨越 ±π 时对差值做角度回绕。