# Small Point-LIO（Batch 版）

本分支基于 [Small Point-LIO](https://github.com/Yancey2023/small_point_lio)（Point-LIO 的点级增量实现），参考 Point-LIWO（Point-LIWO，张昊鹏《高带宽轮式激光惯性里程计》，2025）调整了激光点的更新方式：把逐点 EKF 更新改为 1 ms 批处理更新。


## 与上游的区别

上游 Small Point-LIO 对每个激光点都做一次状态预测和一次 1 维 EKF 更新。本分支把 `batch_dt` 时间窗内的点合成一个批次，每个批次只做一次 EKF 更新：

1. **分批**：从点队列队首开始收集点，批内时间跨度小于 `batch_dt`，且不晚于下一条 IMU。批次时间戳取批内最后一个点的时间。
2. **预测**：把状态预测到批次时间戳。
3. **去畸变**：按匀速模型把批内每个点变换到批次时间戳（论文式 3.44–3.47）。点 j 的 dt_j = t_j − t_batch ≤ 0，`p_w = R·Exp(ω·dt_j)·p_imu + P + v·dt_j`。
4. **残差**：每个点在 iVox 地图中找 5 个近邻并拟合平面，得到一行点到平面残差。匹配、平面拟合和阈值判断与逐点版本相同。雅可比按论文式 3.41 只含 12 维位姿/外参，不含速度。
5. **更新**：批内 N 行残差堆叠后做一次 EKF 更新。实现上先累加 `A = HᵀR⁻¹H`（12×12）和 `b = HᵀR⁻¹z`，再用 `(I + A·P₁₁)⁻¹` 求解。结果与标准形式 `K = PHᵀ(HPHᵀ+R)⁻¹` 代数等价，不需要构造 N×N 矩阵，也不迭代。
6. **建图**：用更新后的状态把去畸变的点加入 iVox。

`batch_dt <= 0` 时退回上游的逐点更新，输出与上游逐字节一致，可用来做 A/B 对比。

改动集中在 `src/small_point_lio/` 下：

| 文件 | 改动 |
| --- | --- |
| `eskf.h` | 新增 `update_batch()`，12×12 内完成堆叠更新 |
| `estimator.cpp/.h` | 新增 `h_batch()`，批内去畸变、匹配、累加 HᵀR⁻¹H 和 HᵀR⁻¹z |
| `small_point_lio.cpp/.h` | 新增 `handle_point_batch()`，在主循环中与 IMU 按时间戳归并 |
| `parameters.cpp/.h` | 新增参数 `batch_dt` |

## 已知问题

- **批次步骤没有做协方差预测**：`handle_point_batch()` 只调用 `predict_state`。协方差只在 IMU 更新时预测，这和原逐点路径的做法相同。早期设计里写的是"先预测状态和协方差"，实际代码不是这样。
- **批次可能跨帧**：批次只在遇到下一条 IMU 或时间跨度达到 `batch_dt` 时截断，没有按帧强制截断，所以一个批次可能跨过帧边界。最长不超过 1 ms，测试结果里没有看到影响。

## 构建与运行

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 launch small_batch_lio small_point_lio.launch.py
```

输出话题：

| 名称 | 说明 |
| --- | --- |
| `/Odometry` | 里程计，`odom` → `base_footprint` |
| `/cloud_registered` | `odom` 坐标系下的点云 |
| TF | `odom` → `base_footprint`，以及 `base_link_position_only` |
| `/map_save` | 保存地图服务（见下文） |

## 参数配置

`config/mid360.yaml`：

```yaml
small_batch_lio:
    ros__parameters:
        lidar_topic: /livox/lidar                  # 点云话题名
        imu_topic: /livox/imu                      # IMU话题名
        lidar_type: livox_custom_msg               # 雷达类型 livox_custom_msg, livox_pointcloud2, custom_mid360_driver, unilidar
        lidar_frame: livox_frame                   # 雷达坐标系
        save_pcd: false                            # 是否保存点云

        # 点云过滤
        point_filter_num: 3                        # 多少个点取一个点
        min_distance: 0.40                         # 点云半径最小值，小于该值会被过滤
        max_distance: 1000.0                       # 点云半径最大值，大于该值会被过滤
        space_downsample: true                     # 是否启用点云降采样
        space_downsample_leaf_size: 0.2            # 点云降采样时使用的栅格大小

        # IMU处理
        gravity: [0.0, 0.0, -9.810]                # 重力
        fix_gravity_direction: false               # 是否收集前200个IMU数据修正重力方向，重力的大小依旧从gravity参数获得
        check_satu: true                           # 是否开启IMU的数据饱和检查
        satu_acc: 5.0                              # IMU的加速度饱和阈值
        satu_gyro: 35.0                            # IMU的角速度饱和阈值
        acc_norm: 1.0                              # IMU的加速度模长

        # 地图
        map_resolution: 0.2                        # 地图分辨率
        init_map_size: 10                          # 接收到多少个点才初始化地图

        # 雷达与IMU相对位姿
        extrinsic_est_en: false                    # 雷达与IMU的相对位姿是否通过预测得到
        extrinsic_T: [-0.011, -0.02329, 0.04412]
        extrinsic_R: [1.0, 0.0, 0.0,
                      0.0, 1.0, 0.0,
                      0.0, 0.0, 1.0]

        # 滤波器参数
        # R
        laser_point_cov: 0.01                      # 激光点的协方差
        imu_meas_acc_cov: 0.01                     # IMU测量的加速度协方差
        imu_meas_omg_cov: 0.01                     # IMU测量的角速度协方差
        # Q
        velocity_cov: 20.0                         # 速度的协方差
        acceleration_cov: 500.0                    # 加速度的协方差
        omg_cov: 1000.0                            # 角速度的协方差
        ba_cov: 0.0001                             # 加速度偏置的协方差
        bg_cov: 0.0001                             # 角速度偏置的协方差
        plane_threshold: 0.1                       # 平面匹配阈值，越小表示越严格
        match_sqaured: 81.0                        # 当前点是否在平面上的阈值，越小表示越严格

        # 批处理
        batch_dt: 0.001                            # 批处理时间窗（秒），窗内的点合并做一次更新；<= 0 时退回逐点更新

        # 数据发布
        publish_odometry_without_downsample: false # 是否发布高频的里程计，需要注意的是这并不能提高里程计的实时性，反而会导致性能下降，建议通过增加点云发布频率来获得高频和高实时性的里程计
```

## 保存地图

1. 在配置文件中把 `save_pcd` 设为 `true`。
2. 运行到建图完成。
3. 调用服务保存地图：

```bash
ros2 service call /map_save std_srvs/srv/Trigger
```
## 上游项目

Small Point-LIO 原作者为 Yingjie Huang，原版速度优化说明见[这篇文章](https://bbs.robomaster.com/article/813022)

## 第三方库

| 项目 | 说明 | 许可证 |
| :---: | :---: | :---: |
| [Eigen](https://gitlab.com/libeigen/eigen) | C++ 线性代数模板库 | [Mozilla Public License Version 2.0](https://gitlab.com/libeigen/eigen/-/blob/master/LICENSE) |
| [unordered_dense](https://github.com/martinus/unordered_dense) | 高速紧凑的哈希表 | [MIT License](https://github.com/martinus/unordered_dense/blob/main/LICENSE) |
| [small_gicp](https://github.com/koide3/small_gicp) | 高效并行的点云配准算法 | [MIT License](https://github.com/koide3/small_gicp/blob/master/LICENSE) |
| [Open3D](https://github.com/isl-org/Open3D) | 3D 数据处理库 | [MIT License](https://github.com/isl-org/Open3D/blob/main/LICENSE) |

## 许可证

Copyright (C) 2025 Yingjie Huang

Copyright (C) 2026 0xUwUi（1 ms 批处理改动）

Licensed under the MIT License. See License.txt in the project root for license information.
