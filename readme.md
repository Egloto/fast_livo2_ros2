# FAST-LIVO2 ROS2

ROS2 Humble 移植版 FAST-LIVO2（LiDAR-Inertial-Visual Odometry），包含 ROS1 bag 桥接工具。
基于 [FAST-LIVO2_ROS2](https://github.com/Vulcan-YJX/FAST-LIVO2_ROS2) 修改，感谢原作者 [Vulcan-YJX](https://github.com/Vulcan-YJX)。

## 1. 代码修复

### LIVMapper.cpp — LIVO 同步修复（2 处）

| 位置 | 修改 | 原因 |
|---|---|---|
| `imu_cbk()` 第 804 行 | 移除 `if (last_timestamp_lidar < 0.0) return;` | 允许 IMU 在收到第一个 LiDAR 之前就开始缓冲，避免 bag 慢速播放时 IMU buffer 为空 |
| `sync_packages()` 第 959 行 | 移除 `|| img_capture_time > imu_newest_time` 条件，只保留 LiDAR 时间检查 | 避免 IMU 积累速度跟不上导致同步永远失败 |

### CMakeLists.txt — 添加 rviz_cfg 安装规则

```cmake
install(DIRECTORY rviz_cfg DESTINATION share/${PROJECT_NAME})
```

### mapping_avia.launch.py — 修复 RViz snap 库冲突

```python
additional_env={'LD_PRELOAD': '/lib/x86_64-linux-gnu/libpthread.so.0'},
```

### fast_livo2.rviz — ROS1 → ROS2 类名迁移

所有类名从 ROS1 格式批量替换为 ROS2 格式：

- `rviz/...` → `rviz_common/...` / `rviz_default_plugins/...`

## 2. 新增文件

### bag_bridge.py

ROS1 bag → ROS2 topic 桥接脚本，处理类型映射：

- `livox_ros_driver/CustomMsg` → `livox_msgs/CustomMsg`

## 3. 环境依赖

```bash
# ROS2 Humble + workspace
source /opt/ros/humble/setup.bash
source install/setup.bash

# ROS1 bag 读取工具
pip3 install rosbags

# RViz 修复（snap 环境冲突）
export LD_PRELOAD=/lib/x86_64-linux-gnu/libpthread.so.0
```

## 4. 运行方式

**终端 1 — 启动 SLAM：**

```bash
cd /home/egloto/fast_livo2_ros2
source install/setup.bash
ros2 launch fast_livo mapping_avia.launch.py
```

**终端 2 — 播放 bag：**

```bash
cd /home/egloto/fast_livo2_ros2
source install/setup.bash
python3 bag_bridge.py CBD_Building_01.bag
```

> 测试用 bag 文件下载：[Google Drive](https://drive.google.com/drive/folders/1bf5LQ8iSxw-fD8BObZmouw7lRxNacfrA)
123456