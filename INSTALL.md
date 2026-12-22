# 352 云图 · CloudAtlas V1.0.4

本仓库根目录对应 352 的 cloud_atlas 功能包。原 StarMap 项目可以通过提交 67ef982b3f4af71bbc445dba9b0a9abebf178a46 查阅。当前模块依赖平台 robot_profile、chassis_guard、ros_runtime 和宿主 ROS 2 Jazzy。主机配置、现场地图和设备数据不在本仓库。

## 恢复第三方 Qt 运行时

使用 Linux x86_64，在独立工作目录签出后运行以下命令。不要在正在运行的应用目录操作。

    python3 restore_qt.py
    sha256sum -c --quiet test-files.sha256

Qt 二进制运行时不进入 Git。脚本通过 pip 获取 PyQt5-Qt5 5.15.19 的 manylinux2014_x86_64 wheel，核对 wheel SHA-256 和每个文件的原始哈希。离线使用时，可把已下载的同版本 wheel 路径作为脚本唯一参数。脚本只补充缺失的 Qt 依赖，不覆盖本地文件。恢复后核对全部 4183 个原清单文件。

## 开发和运行

源码位于 src，安装产物位于 install/lib/cloud_atlas，启动及检查脚本在 bin 中。仓库附加的 INSTALL.md、restore_qt.py 和 Git 元数据用于开发，正式打包以原清单为准。启动方式和运行数据目录见 README.md。
