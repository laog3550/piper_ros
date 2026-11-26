# RealSense 硬件时钟回绕修复

适用于本项目使用的 librealsense v2.58.4。顶部 D455 的硬件微秒计数回绕时，原实现没有同步平移最后一次查询时间，导致全局时间映射出现约一分钟的漂移。现场日志与该回绕时刻吻合。

补丁来源：https://github.com/realsenseai/librealsense/commit/9033f1a3280ba5cd7f4b6523076da2474407ebac ，保留上游原始补丁及许可证。补丁同步更新回绕基准，并限制系数混合权重，不修改采集器保存的原始 Header。

## 构建与启用

在独立源码目录执行，安装至用户目录，保留系统库：

```bash
git clone --depth 1 --branch v2.58.4 https://github.com/realsenseai/librealsense.git librealsense-wrapfix
cd librealsense-wrapfix
git apply /home/mips/piper_ros/tools/camera_calibration/patches/librealsense-2.58.4-hw-clock-wrap.patch
cmake -S . -B build-piper -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_WITH_DDS=OFF -DBUILD_UNIT_TESTS=OFF -DBUILD_PYTHON_BINDINGS=OFF -DCMAKE_INSTALL_PREFIX="$HOME/.local/librealsense-piper-wrapfix"
cmake --build build-piper -j 8
cmake --install build-piper
```

`start_cameras.launch.py` 检测到上述目录中的修复库时，默认仅为顶部节点配置库路径。可使用 `realsense_library_dir` 显式指定目录；传入空字符串可回退系统库。部署后须核对驱动 `/proc/<pid>/maps` 实际加载路径和 SHA-256。

## 验证范围

回归测试使用上游包含时钟漂移、采样抖动及交错帧查询的回绕场景；现场还须检查 Header 单调性、实际图像落盘、跨相机和 CAN 对齐。120 秒普通运行不能替代跨实际硬件回绕的长时测试（硬件计数周期约71.6分钟）。
