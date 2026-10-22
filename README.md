# 星图三维建图 · StarMap

ROS 2 功能包：`starmap_3d_mapping`。用于激光惯性三维建图、关键帧回环优化、保存地图后的定位与重定位，带独立桌面测试界面。

## 能力

- AIRY 点云与内置 IMU 接入 FAST-LIO2，输出连续里程计与三维点云。
- 关键帧存储、回环几何验证、位姿图优化及完成建图后的地图去噪。
- 可选择 Context 或 Plane 定位，默认 Context；保存地图支持再次加载重定位。
- 三维交互预览、实时点云、手动重定位、显式保存地图和键盘底盘控制。
- 为配套的 [星途三维导航](https://github.com/liangxinfeng/starpath_3d_navigation) 提供地图与全局定位。

## 构建与启动

已在 Ubuntu 24.04 / ROS 2 Jazzy 环境验证。将仓库克隆到 `~/ros2_ws/src/starmap_3d_mapping`。

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select starmap_3d_mapping --executor sequential --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run starmap_3d_mapping airy_ui.py
# 无界面建图
ros2 launch starmap_3d_mapping mapping.launch.py
# 已有地图定位
ros2 launch starmap_3d_mapping mapping.launch.py mode:=localization map_path:=/absolute/path/manifest.json
```

## 依赖与设备配置

依赖 PCL、Eigen、OpenMP、NumPy、SciPy、PyQt5 及 `package.xml` 中的 ROS 依赖。硬件接入还依赖原厂机器人 SDK、AIRY 共享内存/IMU 数据、机器人 URDF，以及 `control_center_chassis_guard`。这些设备驱动与模型需单独安装，仓库不包含厂商 SDK。

包名与产品名称不绑定机器人编号，但当前随附硬件配置仍来自已经验证的 AIRY/S3 设备；配置文件名、传感器标定、速度话题及 SDK 路径保留兼容。换设备必须核对外参、模型、话题和驱动，不能将当前配置视为通用标定。

## 数据兼容与接口

沿用 `/airy_fast_lio/` 话题及 `airy_global -> airy_map -> airy_imu` 坐标系。地图继续保存在 `~/ros2_ws/maps/airy_3d/`；已有 `manifest.json`、PCD、关键帧和标定数据无需改名。个人过滤配置与恢复缓存仍读取原目录 `.config/airy_fast_lio_mapping`、`.cache/airy_fast_lio_mapping`，避免丢失已标定模板。

仅显式保存才生成正式地图；启动定位不新建地图。首次启动需静止初始化，实际运动和精度需现场验证。配套导航通过独立包连接，不替换控制中心原二维导航。

算法细节见 [LOCALIZATION.md](LOCALIZATION.md)，来源与许可见 [UPSTREAM.md](UPSTREAM.md) 和 [LICENSE](LICENSE)。旧版本实现与验证记录见 [历史说明](docs/IMPLEMENTATION_HISTORY.md)，历史段落中的限制以当前源码和配置为准。
