# Commit 4 — Livox MID‑360 仿真扫描索引修复

## 根因与修复范围

这次只处理 Livox 仿真插件的整数索引问题。上一轮仿真经过约 19 小时 17 分钟实际时间，内核记录 Gazebo 传感器线程收到 SIGSEGV。GDB 的栈是 `RaySensor::UpdateImpl → OnNewLaserScans → InitializeRays`。现场 `currStartIndex=2147480000`，帧内第 3649 个采样点的逻辑序号为 `2147483648`。原实现将整个跨帧序号放进 32 位 `int k`，当前编译产物实际存入 `-2147483648`。对 800000 取模得到 `-283648`，随后访问 `aviaInfos` 越界。原始证据归档在 `/home/dobby/livox-commit4-evidence.GItI4o`，包括 `crash-gdb.txt`、`crash-launch.log` 和旧动态库。原始 Apport 转储仍在 `/var/crash/_usr_bin_gzserver-11.10.2.1000.crash`，取证时使用的旧库 Build ID 为 `0e87ea15eb2cb18462c622777214479b5888d86f`。上一轮放在虚拟机 `/tmp` 的文本报告本次已找不到，GDB 栈已从保留的原始转储重新提取。

## 实现与文件

`/home/dobby/scan/src/livox_laser_simulation_ros2/include/ros2_livox/scan_pattern.hpp` 新增生产代码和测试共用的 `ScanPattern`。读表游标始终在 `[0, table_size-1]`。推进时先对位移取模，再比较距表尾的距离，只有和值小于表长才相加，否则用减法回绕。每束射线按实际降采样步长推进帧内相位，下一帧仍由帧首相位按原始 `samples` 推进。射线数量为 `1 + (samples - 1) / downsample`，可覆盖不整除及步长大于采样数的配置，也检查射线编号和 PointCloud2 行大小的类型上限。

`/home/dobby/scan/src/livox_laser_simulation_ros2/src/livox_points_plugin.cpp` 中的 `Load()` 和 `InitializeRays()` 复用同一套有界扫描顺序。初始化和每帧更新前都检查射线数量与对象有效性；异常帧在读取距离和反射值及发布点云之前被丢弃。`GetRange()` 与 `GetRetro()` 的编号来自刚校验过的同一射线数组。头文件 `include/ros2_livox/livox_points_plugin.h` 用有界游标和初始化就绪标志替代原跨帧绝对计数及重复扫描表长度。基类 `RayPlugin::Load()` 先挂接扫描回调，`OnNewLaserScans()` 通过 acquire 检查就绪，等待 `Load()` 在所有成员及射线准备完毕后以 release 发布状态。

`include/ros2_livox/csv_reader.hpp` 验证 CSV 是否可读、有有效三列记录，排除 NaN、无穷值和非法数字。MID‑360 原始 CSV、10 Hz、每帧 10000 点、降采样 1、角度、外参、范围、噪声和射线求交沿用现有配置。点云仍发布到 `/livox/lidar`，frame 为 `livox_frame`，原字段维持 `x, y, z, intensity, time, tag, line`，每点 `time=0`。本次没有改动探索与导航业务模块。

## 边界回归和编译

`test/test_scan_pattern.cpp` 和 `CMakeLists.txt` 增加自动测试。用故障参数检查完整 10000 点，其中第 3649 个点返回正确索引 `283648`。逐点按数学参考式对照普通序列、表头表尾、恰好到表尾、跨表尾、跨多个周期及多帧序列。测试覆盖整除和不整除、步长大于一帧、非正降采样按原规则纠正、非法采样数、异常 CSV 及缺失、过多和空指针射线。另模拟超过一百万帧（累计超过 100 亿个逻辑采样位置），并验证接近 64 位上限的安全回绕。

`livox_scan_pattern`、`livox_range_initialization`、cppcheck、xmllint 通过。独立编译生产索引测试并运行 AddressSanitizer 和 UndefinedBehaviorSanitizer 通过。完整 CTest 的 copyright、cpplint、lint_cmake、uncrustify 四项失败在基线 `93857bb` 上逐项复现，本次未统一重排插件的历史格式。构建只针对 `ros2_livox_simulation`。首次新增测试目标遇到 CMake 默认 C++14，已为该测试目标明确启用 C++17，重编通过。构建、测试和 sanitizer 实际输出保存在上述证据目录。

## Gazebo 与恢复核验

两次实际 Go2 Gazebo 验证均通过 `/proc/<gzserver PID>/maps` 确认加载了新库 `/home/dobby/scan/build/ros2_livox_simulation/libros2_livox.so`。它是 `/home/dobby/scan/install/ros2_livox_simulation/lib/libros2_livox.so` 的实际目标。SHA-256 为 `6ee4964330a838d921071d57239b2b64ef24cac6a97a5432c4fa4e286cf8f4db`。运行日志显示扫描表 800000 条、每帧 10000 点、降采样 1。两轮收到的所有 `/livox/lidar` 消息均核对了点数、字段、点尺寸、帧名与逐点零时间偏移。

普通启动记录了 72 帧 Livox、64 条 FAST‑LIO `/Odometry` 和 11 份不同内容的 `/octomap_full`。断点恢复记录了 184 帧 Livox、168 条 FAST‑LIO 里程计和 18 份不同内容的 OctoMap。恢复后 Manager 创建了新任务 `5809e557-6a72-4b55-83d6-ff68c669cfd6` 和首层会话 `8fe5f50c-5cae-4c61-b7dd-9183331b8309`，日志确认 Explorer 已进入运行。两轮 `gzserver` 均在测试主动关闭时正常退出；运行期间未发现 Livox 的段错误、射线数量错误或畸形点云。

SSH 测试启动中 `gzclient` 单独以 `-6` 退出，因此本轮验证涵盖 Gazebo 服务端和 ROS 数据链，桌面渲染未验证。主动关闭后，普通启动的 `octomap_server_node` 记录一次 `-11`，两轮的 `contact_sensor` 都记录了 `-6`。这些退出发生在本次验证的结果边界之外或主动关闭阶段，运行数据在关闭前已采集；此项故障未归因于 Livox。原始验证日志与计数分别保存在 `fresh.verified-launch.log`、`resume.verified-launch.log` 和对应的 `.verified.json` 中。

原断点位于 `/home/dobby/scan/checkpoints/fresh.azmg97`，最新世代为 `generation-1795687758140898977-42d91abf`，保存状态为第一层探索中，仿真时间 `21485.580 s`。恢复前通过项目加载器校验了场景哈希、OctoMap、点云和位姿，另用 `cp -a` 制作独立备份。测试写入另一个恢复副本，原断点与备份逐文件对照一致。恢复时复用保存地图和位姿，在定位验证通过后建立新的任务 ID 和楼层会话，不沿用旧授权。验证结束后停止了本次测试启动的进程。

本次用生产索引逻辑的边界测试跨越原故障点，Gazebo 采用正常配置短时验证；未在正式 Gazebo 模型注入游标，未实际重跑此前六小时仿真时长。第一层探索效率与其他节点的关闭异常留在各自的排查范围。

## Git 与回滚

基线为 `93857bb94cfaba138489657c0c5e26c1d4f62a47`，回滚标签为 `baseline/commit4-livox-overflow-start-20261127`。修复在上层工程分支 `feature/commit4-livox-scan-index-fix` 本地独立提交。插件嵌套仓库基线为 `dbac363e867676efbe7394df32fc3a90f4dfa35e`，原有本地修改保留，本次修复只提交到上层工程。用 `git log -1 --format=%H -- COMMIT4_LIVOX_SCAN_INDEX_OVERFLOW_FIX.md` 可查随文档提交的完整哈希。在上层分支以 `git revert <修复提交>` 回滚后重新构建 Livox 包即可恢复基线代码和动态库。原断点在该回滚操作之外。
