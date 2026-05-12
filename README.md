# XICP-LIO-SAM-Wheel-Odometry

基于 LIO-SAM（Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping）的扩展版本，增加了轮式里程计（Wheel Odometry）约束支持和XICP：在lidar在退化环境下的点云匹配。

## 项目结构

```
├── CMakeLists.txt          # catkin 构建配置
├── package.xml             # ROS 包描述
├── launch/
│   ├── run.launch          # ROS1 launch 文件
│   └── run.launch.py       # ROS2 launch 文件（备选）
├── config/
│   ├── params.yaml         # 参数配置
│   ├── rviz2.rviz          # RViz 配置
│   └── robot.urdf.xacro   # 机器人 URDF 模型
├── include/liwo_sam/       # 头文件
│   ├── utility.hpp
│   └── xicp.hpp
├── src/                    # 源文件
│   ├── featureExtraction.cpp
│   ├── imageProjection.cpp
│   ├── imuPreintegration.cpp
│   └── mapOptmization.cpp
├── msg/                    # 自定义消息
│   └── CloudInfo.msg
└── srv/                    # 自定义服务
    └── SaveMap.srv
```

## 依赖

| 依赖 | 版本 |
|------|------|
| ROS | Noetic (ROS1) |
| OpenCV | 4.x |
| PCL | 1.12 |
| GTSAM | 4.x |
| Ceres Solver | 2.0 |
| Eigen3 | 3.4 |
| OpenMP | 4.5 |
| Boost | 1.74 |

## 节点说明

| 节点名 | 可执行文件 | 功能 |
|--------|-----------|------|
| `liwo_sam_imuPreintegration` | `liwo_sam_imuPreintegration` | IMU 预积分与里程计预测 |
| `liwo_sam_imageProjection` | `liwo_sam_imageProjection` | 点云投影与去畸变 |
| `liwo_sam_featureExtraction` | `liwo_sam_featureExtraction` | 点云特征提取（边缘/平面） |
| `liwo_sam_mapOptimization` | `liwo_sam_mapOptimization` | 因子图优化与全局建图 |

## 安装

### 1. 系统依赖

```bash
# ROS Noetic (需已安装)
# 系统库
sudo apt install -y \
    libpcl-dev \
    libopencv-dev \
    libceres-dev \
    libeigen3-dev \
    libgoogle-glog-dev \
    libgflags-dev \
    ros-noetic-tf2 \
    ros-noetic-tf2-ros \
    ros-noetic-tf2-geometry-msgs \
    ros-noetic-tf2-sensor-msgs \
    ros-noetic-tf2-eigen \
    ros-noetic-pcl-conversions \
    ros-noetic-pcl-msgs
```

### 2. 编译 GTSAM

```bash
cd /tmp
git clone https://github.com/borglab/gtsam.git
cd gtsam
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)
```

确保 `/tmp/gtsam/build/gtsam/libgtsam.so` 存在。

### 3. 修复 cv_bridge OpenCV 路径（Ubuntu 22.04 ROS Noetic）

系统上的 `cv_bridge` 可能链接了错误的 OpenCV 库路径，需要修正：

```bash
sudo sed -i.bak \
    's|/usr/local/lib/libopencv_core.so.3.4.15|/usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5d|g;
     s|/usr/local/lib/libopencv_imgproc.so.3.4.15|/usr/lib/x86_64-linux-gnu/libopencv_imgproc.so.4.5d|g;
     s|/usr/local/lib/libopencv_imgcodecs.so.3.4.15|/usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5d|g;
     s|/usr/local/include|/usr/include/opencv4|g' \
    /opt/ros/noetic/share/cv_bridge/cmake/cv_bridgeConfig.cmake
```

### 4. 修复 orocos-kdl 库路径

```bash
sudo mkdir -p /usr/local/lib
sudo ln -sf /usr/lib/x86_64-linux-gnu/liborocos-kdl.so     /usr/local/lib/liborocos-kdl.so
sudo ln -sf /usr/lib/x86_64-linux-gnu/liborocos-kdl.so.1.5 /usr/local/lib/liborocos-kdl.so.1.5
```

### 5. 编译项目

```bash
# 进入 catkin workspace
cd ~/catkin_ws

# 创建符号链接（或将项目放入 src/）
ln -s /path/to/XICP-LIO-SAM-Wheel-odometry-main src/liwo_sam

# 编译
source /opt/ros/noetic/setup.bash
catkin_make \
    -DGTSAM_DIR=/tmp/gtsam/build \
    -DCATKIN_WHITELIST_PACKAGES="liwo_sam" \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

编译产物位于 `devel/lib/liwo_sam/` 目录。

## 配置

编辑 `config/params.yaml` 适配你的传感器和机器人：

```yaml
# 关键参数
pointCloudTopic: "/velodyne_points"          # LiDAR 话题
imuTopic: "/imu/data"                        # IMU 话题
wheelOdomTopic: "/diff_drive_controller/odom" # 轮式里程计话题
sensor: velodyne                             # LiDAR 类型 (velodyne/ouster/livox)
N_SCAN: 16                                   # LiDAR 线数
diffDriveRobot: true                         # 差速驱动模式
use_sim_time: false                          # 使用实际时间
```

完整参数说明见 `config/params.yaml` 内的注释。

## 启动

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roslaunch liwo_sam run.launch
```

启动后会自动运行以下节点：
1. `map_to_odom` — 静态 TF 发布 (map → odom)
2. `liwo_sam_imuPreintegration`
3. `liwo_sam_imageProjection`
4. `liwo_sam_featureExtraction`
5. `liwo_sam_mapOptimization`
6. `rviz` — RViz 可视化

如需指定自定义参数文件：

```bash
roslaunch liwo_sam run.launch params_file:=/path/to/your_params.yaml
```

## 话题接口

### 订阅

| 话题 | 类型 | 说明 |
|------|------|------|
| `/velodyne_points` | `sensor_msgs/PointCloud2` | 原始 LiDAR 点云 |
| `/imu/data` | `sensor_msgs/Imu` | IMU 数据 |
| `/diff_drive_controller/odom` | `nav_msgs/Odometry` | 轮式里程计 |
| `/odometry/gpsz` | `nav_msgs/Odometry` | GPS 里程计（可选） |

### 发布

| 话题 | 类型 | 说明 |
|------|------|------|
| `/odometry/imu` | `nav_msgs/Odometry` | IMU 预积分里程计 |
| `/lio_sam/mapping/odometry` | `nav_msgs/Odometry` | 最终优化后的里程计 |
| `/lio_sam/mapping/map_global` | `sensor_msgs/PointCloud2` | 全局地图点云 |
| `/lio_sam/mapping/path` | `nav_msgs/Path` | 轨迹路径 |

## 框架

| 坐标系 | 说明 |
|--------|------|
| `map` | 世界坐标系（固定） |
| `odom` | 里程计坐标系 |
| `base_link` | 机器人本体 |
| `lidar_link` | LiDAR 坐标系 |

## 许可

BSD License — 详见 LICENSE 文件。

## 参考

- [LIO-SAM (原版)](https://github.com/TixiaoShan/LIO-SAM)
- [GTSAM](https://github.com/borglab/gtsam)
-[liwo-sam](https://github.com/qarol46/LIWO-SAM)
